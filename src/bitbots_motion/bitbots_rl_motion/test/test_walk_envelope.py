"""Unit and integration tests for valid walk velocity envelopes, envelope sweeps, and --notify."""

from __future__ import annotations

import json
import math
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest
from bitbots_rl_motion.evaluation.cli import _normalize_negative_ray_args
from bitbots_rl_motion.evaluation.cli import main as walk_cli_main
from bitbots_rl_motion.evaluation.envelope import (
    ENVELOPE_FILENAME,
    TeleopEnvelopeFit,
    ThetaSlice,
    ValidityCriteria,
    WalkEnvelope,
    fit_teleop_envelope,
)
from bitbots_rl_motion.evaluation.kick_cli import main as kick_cli_main
from bitbots_rl_motion.evaluation.policy import WalkPolicyRunner, load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import RolloutResult, SimulationSnapshot
from bitbots_rl_motion.evaluation.state import send_desktop_notification
from bitbots_rl_motion.evaluation.sweep import (
    RaySpec,
    SweepConfig,
    build_ray_preset,
    sweep_ray,
)


def _dummy_snapshot() -> SimulationSnapshot:
    return SimulationSnapshot(
        qpos=np.zeros(7, dtype=np.float64),
        qvel=np.zeros(6, dtype=np.float64),
        ctrl=np.zeros(1, dtype=np.float64),
        policy_state=WalkPolicyRunner(load_walk_policy_config()).get_state(),
        stance_name="walkready",
        settle_duration=1.0,
        settled_base_z=0.35,
        settled_tilt_deg=1.0,
    )


class _SaturatingWalkSim:
    """Fake simulator where actual velocity tracks up to 1.0 m/s, saturates, and falls above 2.5 m/s."""

    def evaluate(
        self,
        snapshot: SimulationSnapshot,
        cmd_vel: tuple[float, float, float],
        eval_duration: float = 4.0,
        warmup_duration: float = 1.5,
        stop_signal: bool = False,
        seed: int | None = None,
    ) -> RolloutResult:
        del snapshot, stop_signal, seed
        vx, vy, vz = cmd_vel
        speed = math.hypot(vx, vy)
        if speed > 2.5 + 1e-9 or abs(vz) > 3.0 + 1e-9:
            return RolloutResult(
                cmd_vel=cmd_vel,
                survived=False,
                fall_reason="tilt",
                time_to_fall=1.2,
                eval_duration=eval_duration,
                warmup_duration=warmup_duration,
                actual_vel=None,
                actual_vel_std=None,
                tracking_error=None,
                max_tilt_deg=65.0,
                min_base_z=0.12,
                mean_base_z=0.25,
                final_position_xy=(0.0, 0.0),
            )
        scale = min(1.0, 1.0 / speed) if speed > 1e-9 else 1.0
        act_vx = vx * scale
        act_vy = vy * scale
        act_vz = max(-2.0, min(2.0, vz))
        return RolloutResult(
            cmd_vel=cmd_vel,
            survived=True,
            fall_reason=None,
            time_to_fall=None,
            eval_duration=eval_duration,
            warmup_duration=warmup_duration,
            actual_vel=(act_vx, act_vy, act_vz),
            actual_vel_std=(0.01, 0.01, 0.01),
            tracking_error=(act_vx - vx, act_vy - vy, act_vz - vz),
            max_tilt_deg=5.0,
            min_base_z=0.33,
            mean_base_z=0.34,
            final_position_xy=(act_vx * eval_duration, act_vy * eval_duration),
        )


def test_validity_criteria_checks_tracking_drift_and_survival() -> None:
    vc = ValidityCriteria(
        linear_atol=0.15,
        linear_rtol=0.20,
        angular_atol=0.20,
        angular_rtol=0.20,
        min_survival_rate=1.0,
    )
    # Good tracking
    assert vc.is_valid((1.0, 0.0, 0.0), (0.92, 0.05, 0.04), 1.0)
    # Survival rate below threshold
    assert not vc.is_valid((1.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.67)
    # Missing actual velocity
    assert not vc.is_valid((1.0, 0.0, 0.0), None, 1.0)
    # Lateral drift violates linear tolerance (0.15 + 0.20 * 1.0 = 0.35)
    assert not vc.is_valid((1.0, 0.0, 0.0), (1.0, 0.50, 0.0), 1.0)
    # Uncommanded yaw drift violates angular tolerance (0.20)
    assert not vc.is_valid((1.0, 0.0, 0.0), (1.0, 0.0, 0.35), 1.0)

    roundtrip = ValidityCriteria.from_dict(vc.to_dict())
    assert roundtrip == vc

    with pytest.raises(ValueError):
        ValidityCriteria(min_survival_rate=0.0)


def test_theta_slice_cyclic_polar_interpolation() -> None:
    s = ThetaSlice(
        theta=0.0,
        origin_valid=True,
        angles_rad=(0.0, math.pi / 2.0, math.pi, 3.0 * math.pi / 2.0),
        radii=(2.0, 1.0, 1.5, 1.0),
    )
    assert s.max_speed_at(0.0) == pytest.approx(2.0)
    assert s.max_speed_at(math.pi / 4.0) == pytest.approx(1.5)
    # Wraparound across 2*pi -> 0 (at -pi/4 == 7*pi/4, midpoint between 1.0 and 2.0)
    assert s.max_speed_at(-math.pi / 4.0) == pytest.approx(1.5)
    assert s.max_speed_at(7.0 * math.pi / 4.0) == pytest.approx(1.5)

    invalid_slice = ThetaSlice(theta=3.0, origin_valid=False, angles_rad=(0.0, math.pi), radii=(1.0, 1.0))
    assert invalid_slice.max_speed_at(0.0) == 0.0


def test_walk_envelope_clamp_for_theta_and_joystick(tmp_path: Path) -> None:
    angles = (0.0, math.pi / 2.0, math.pi, 3.0 * math.pi / 2.0)
    env = WalkEnvelope(
        theta_min=-2.0,
        theta_max=2.0,
        slices=[
            ThetaSlice(theta=-2.0, origin_valid=True, angles_rad=angles, radii=(0.5, 0.25, 0.25, 0.25)),
            ThetaSlice(theta=0.0, origin_valid=True, angles_rad=angles, radii=(2.0, 1.0, 1.5, 1.0)),
            ThetaSlice(theta=2.0, origin_valid=True, angles_rad=angles, radii=(0.5, 0.25, 0.25, 0.25)),
        ],
    )

    # Interior point stays unchanged
    assert env.clamp(0.0, 1.0, 0.0) == pytest.approx((0.0, 1.0, 0.0))
    assert env.is_within_envelope(0.0, 1.0, 0.0)

    # Rotation prioritized first, then move direction preserved
    t_c, x_c, y_c = env.clamp(5.0, 4.0, 0.0)
    assert t_c == pytest.approx(2.0)
    assert x_c == pytest.approx(0.5)
    assert y_c == pytest.approx(0.0)

    # Curried theta -> (x, y) -> (theta, x, y) matches clamp()
    fn = env.for_theta(1.0)
    # At theta=1.0 (midpoint between 0 and 2), forward radius = (2.0 + 0.5) / 2 = 1.25, left = (1.0 + 0.25)/2 = 0.625
    # At 45 deg, interpolated radius = (1.25 + 0.625) / 2 = 0.9375
    expected = env.clamp(1.0, 3.0, 3.0)
    assert fn(3.0, 3.0) == pytest.approx(expected)
    assert math.atan2(expected[2], expected[1]) == pytest.approx(math.pi / 4.0)
    assert math.hypot(expected[1], expected[2]) == pytest.approx(0.9375)

    # Safety margin shrinks both rotation and translational speed
    t_m, x_m, y_m = env.clamp(5.0, 10.0, 0.0, safety_margin=0.8)
    assert t_m == pytest.approx(1.6)
    # At theta=1.6, raw forward radius = 0.2*2.0 + 0.8*0.5 = 0.8, times 0.8 = 0.64
    assert x_m == pytest.approx(0.64)
    assert y_m == pytest.approx(0.0)
    assert env.is_within_envelope(t_m, x_m, y_m)

    # Normalized joystick mapping stays strictly within envelope across full stick range
    for jt in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for jx, jy in ((1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (-0.7, 0.4), (0.0, 0.0)):
            out = env.map_joystick(jt, jx, jy, safety_margin=0.9)
            assert env.is_within_envelope(*out)

    # Atomic JSON save/load round-trip
    out_path = tmp_path / ENVELOPE_FILENAME
    env.save(out_path)
    loaded = WalkEnvelope.load(out_path)
    assert loaded.theta_min == env.theta_min
    assert loaded.theta_max == env.theta_max
    assert loaded.clamp(1.0, 3.0, 3.0) == pytest.approx(expected)


def test_build_envelope_preset_structure_and_negative_arg_normalization() -> None:
    rays = build_ray_preset(
        "envelope",
        planar_angles=8,
        theta_values=[-1.0, 0.0, 1.0],
        linear_max=2.0,
        linear_step=0.2,
        linear_tol=0.05,
        angular_max=4.0,
        angular_step=0.5,
        angular_tol=0.1,
    )
    # 2 pure rotation rays + 3 theta slices * 8 angles = 26 rays
    assert len(rays) == 26
    names = {r.name for r in rays}
    assert {"+vtheta", "-vtheta", "+vx", "-vx", "+vy", "-vy"}.issubset(names)

    slice_rays = [r for r in rays if r.is_planar_slice]
    assert len(slice_rays) == 24
    thetas = sorted({round(r.slice_theta, 6) for r in slice_rays})
    assert thetas == [-1.0, 0.0, 1.0]

    # Verify negative --theta-values normalization for argparse
    normalized = _normalize_negative_ray_args(
        ["--preset", "envelope", "--theta-values", "-3.0:3.0:0.5", "--ray", "-1,0,0"]
    )
    assert normalized == ["--preset", "envelope", "--theta-values=-3.0:3.0:0.5", "--ray=-1,0,0"]


def test_sweep_ray_refines_validity_boundary_separately_from_fall_boundary() -> None:
    sim = _SaturatingWalkSim()
    snap = _dummy_snapshot()
    ray = RaySpec(
        name="+vx",
        direction=(1.0, 0.0, 0.0),
        max_bound=3.0,
        coarse_step=0.5,
        tolerance=0.02,
        units="m/s",
    )
    vc = ValidityCriteria(linear_atol=0.15, linear_rtol=0.20, angular_atol=0.20, angular_rtol=0.20)
    cfg = SweepConfig(eval_duration=2.0, warmup_duration=0.5, trials_per_point=1, validity_criteria=vc)
    res = sweep_ray(sim, snap, ray, cfg)

    # Robot stays upright until 2.5 m/s
    assert res.max_stable_magnitude == pytest.approx(2.5, abs=0.03)
    # Actual speed saturates at 1.0 m/s, so error = cmd - 1.0 <= 0.15 + 0.20 * cmd  =>  0.80 * cmd <= 1.15  =>  cmd <= 1.4375
    assert res.max_valid_magnitude == pytest.approx(1.4375, abs=0.03)
    assert res.max_valid_magnitude < res.max_stable_magnitude


def test_send_desktop_notification_behaviour() -> None:
    with (
        patch("bitbots_rl_motion.evaluation.state.shutil.which", return_value="/usr/bin/notify-send"),
        patch("bitbots_rl_motion.evaluation.state.subprocess.run") as mock_run,
    ):
        mock_run.return_value = MagicMock(returncode=0)
        assert send_desktop_notification("Test Title", "Test Body") is True
        mock_run.assert_called_once()
        cmd = mock_run.call_args[0][0]
        assert cmd[0] == "/usr/bin/notify-send"
        assert "Test Title" in cmd
        assert "Test Body" in cmd

    with patch("bitbots_rl_motion.evaluation.state.shutil.which", return_value=None):
        assert send_desktop_notification("Test Title", "Test Body") is False


def test_envelope_cli_end_to_end_resume_and_notify(tmp_path: Path) -> None:
    out_dir = tmp_path / "envelope_run"
    with patch("bitbots_rl_motion.evaluation.cli.send_desktop_notification", return_value=True) as mock_notify:
        rc = walk_cli_main(
            [
                "--preset",
                "envelope",
                "--theta-values",
                "-0.5,0.0,0.5",
                "--planar-angles",
                "4",
                "--linear-max",
                "0.4",
                "--linear-step",
                "0.4",
                "--linear-tol",
                "0.2",
                "--angular-max",
                "0.6",
                "--angular-step",
                "0.6",
                "--angular-tol",
                "0.3",
                "--trials",
                "2",
                "--sim-noise",
                "--settle-duration",
                "0.4",
                "--eval-duration",
                "1.0",
                "--warmup-duration",
                "0.3",
                "--workers",
                "1",
                "--notify",
                "--quiet",
                "-o",
                str(out_dir),
            ]
        )
        assert rc == 0
        mock_notify.assert_called_once()

    assert (out_dir / "status.json").is_file()
    assert (out_dir / "results.json").is_file()
    assert (out_dir / ENVELOPE_FILENAME).is_file()
    assert (out_dir / "summary.csv").is_file()
    assert (out_dir / "samples.csv").is_file()
    assert (out_dir / "theta_envelope_slices.png").is_file()
    assert (out_dir / "teleop_envelope_fit.png").is_file()
    assert (out_dir / "planar_envelope.png").is_file()

    env = WalkEnvelope.load(out_dir / ENVELOPE_FILENAME)
    assert "teleop_envelope_fit" in env.metadata
    parsed_fit = TeleopEnvelopeFit.from_dict(env.metadata["teleop_envelope_fit"])
    assert parsed_fit.inscribed.max_overshoot <= 1e-6
    assert len(env.slices) >= 3
    theta_c, vx_c, vy_c = env.for_theta(0.0)(5.0, 0.0)
    assert theta_c == pytest.approx(0.0)
    assert env.is_within_envelope(theta_c, vx_c, vy_c)

    # Recomputing envelope from results.json with stricter criteria should be <= original radius
    strict = WalkEnvelope.from_results_json(
        out_dir / "results.json",
        validity=ValidityCriteria(linear_atol=0.05, linear_rtol=0.05, angular_atol=0.05, angular_rtol=0.05),
    )
    assert strict.max_linear_speed(0.0, 0.0) <= env.max_linear_speed(0.0, 0.0) + 1e-9

    # Resume and extend with one more theta slice without repeating base parameters
    with patch("bitbots_rl_motion.evaluation.cli.send_desktop_notification", return_value=True) as mock_notify2:
        rc2 = walk_cli_main(
            [
                "--resume",
                str(out_dir),
                "--theta-values",
                "1.0",
                "--planar-angles",
                "4",
                "--linear-max",
                "0.4",
                "--linear-step",
                "0.4",
                "--linear-tol",
                "0.2",
                "--workers",
                "1",
                "--no-plots",
                "--quiet",
            ]
        )
        assert rc2 == 0
        mock_notify2.assert_not_called()

    results_data = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
    # Initial: 2 rot + 3*4 = 14 rays; added: 1*4 = 4 rays (rot rays deduplicated) => 18 rays total
    assert len(results_data["rays"]) == 18


def test_fit_teleop_envelope_recovers_turn_coupled_ellipse() -> None:
    vx_true, vy_true, w_true, c_true = 2.4, 1.8, 4.0, 0.6
    angles = tuple(i * (2.0 * math.pi / 16) for i in range(16))
    slices = []
    for th in (-4.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0):
        scale = 1.0 - c_true * abs(th) / w_true
        radii = tuple(scale / math.hypot(math.cos(a) / vx_true, math.sin(a) / vy_true) for a in angles)
        slices.append(ThetaSlice(theta=th, origin_valid=True, angles_rad=angles, radii=radii))

    env = WalkEnvelope(theta_min=-5.0, theta_max=5.0, slices=slices)
    fit = fit_teleop_envelope(env)

    assert fit.inscribed.w_max == pytest.approx(w_true)
    assert fit.inscribed.vx_max == pytest.approx(vx_true, abs=0.03)
    assert fit.inscribed.vy_max == pytest.approx(vy_true, abs=0.03)
    assert fit.inscribed.turn_coupling == pytest.approx(c_true, abs=0.03)
    assert fit.inscribed.max_overshoot <= 1e-6
    assert fit.inscribed.mean_radius_coverage >= 0.98

    assert fit.best_fit.vx_max == pytest.approx(vx_true, abs=0.03)
    assert fit.best_fit.vy_max == pytest.approx(vy_true, abs=0.03)
    assert fit.best_fit.turn_coupling == pytest.approx(c_true, abs=0.03)
    assert fit.best_fit.rmse < 0.02

    # Round-trip serialization and clamp consistency
    roundtrip = TeleopEnvelopeFit.from_dict(fit.to_dict())
    assert roundtrip == fit
    assert roundtrip.inscribed.clamp(6.0, 5.0, 0.0) == pytest.approx(
        (w_true, vx_true * (1.0 - c_true), 0.0),
        abs=0.05,
    )


def test_fit_teleop_envelope_handles_out_of_range_theta_and_zero_radius_rays() -> None:
    angles = tuple(i * (2.0 * math.pi / 8) for i in range(8))
    slices = [
        # Out-of-range slices (origin invalid)
        ThetaSlice(theta=-4.0, origin_valid=False, angles_rad=angles, radii=(0.0,) * 8),
        # Asymmetric negative slice beyond +theta_max
        ThetaSlice(theta=-3.0, origin_valid=True, angles_rad=angles, radii=(0.4,) * 8),
        ThetaSlice(theta=-2.5, origin_valid=True, angles_rad=angles, radii=(0.5,) * 8),
        ThetaSlice(theta=-2.0, origin_valid=True, angles_rad=angles, radii=(0.6,) * 8),
        ThetaSlice(theta=-1.5, origin_valid=True, angles_rad=angles, radii=(0.7,) * 8),
        ThetaSlice(theta=0.0, origin_valid=True, angles_rad=angles, radii=(1.0,) * 8),
        ThetaSlice(theta=1.5, origin_valid=True, angles_rad=angles, radii=(0.7,) * 8),
        # One ray fails immediately at mag=0.05 -> radius 0.0 at theta=+2.0
        ThetaSlice(theta=2.0, origin_valid=True, angles_rad=angles, radii=(0.6, 0.6, 0.6, 0.6, 0.6, 0.0, 0.6, 0.6)),
        ThetaSlice(theta=2.5, origin_valid=True, angles_rad=angles, radii=(0.5,) * 8),
        ThetaSlice(theta=4.0, origin_valid=False, angles_rad=angles, radii=(0.0,) * 8),
    ]
    env = WalkEnvelope(theta_min=-3.3, theta_max=2.7, slices=slices)

    fit = fit_teleop_envelope(env)
    # Best fit stays within symmetric valid yaw limit (<= 2.7, so w_max == 2.5)
    assert fit.best_fit.w_max == pytest.approx(2.5)
    assert fit.best_fit.vx_max > 0.0
    assert fit.best_fit.vy_max > 0.0
    # Inscribed shrinks w_max cleanly instead of crashing with ZeroDivisionError
    assert fit.inscribed.vx_max > 0.0
    assert fit.inscribed.vy_max > 0.0
    assert fit.inscribed.w_max <= 2.0
    assert fit.inscribed.max_overshoot <= 1e-6

    # Explicitly pinning w_max over a slice with a zero-radius ray must not raise ZeroDivisionError
    pinned = fit_teleop_envelope(env, w_max=2.5)
    assert pinned.inscribed.vx_max == 0.0
    assert pinned.inscribed.vy_max == 0.0
    assert pinned.best_fit.vx_max > 0.0


def test_kick_cli_notify_flag(tmp_path: Path) -> None:
    out_dir = tmp_path / "kick_notify"
    with patch("bitbots_rl_motion.evaluation.kick_cli.send_desktop_notification", return_value=True) as mock_notify:
        rc = kick_cli_main(
            [
                "--preset",
                "angles",
                "--angles",
                "0",
                "--settle-duration",
                "0.0",
                "--max-duration",
                "0.5",
                "--post-kick-duration",
                "0.2",
                "--workers",
                "1",
                "--no-plots",
                "--notify",
                "--quiet",
                "-o",
                str(out_dir),
            ]
        )
        assert rc == 0
        mock_notify.assert_called_once()
