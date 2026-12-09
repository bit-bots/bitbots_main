#!/usr/bin/env python3
"""Render the ``cmd_vel`` stream of a rosbag as an mp4 video.

The video shows the three walked components of the ``geometry_msgs/Twist`` and
the out-of-band stand request that the remaining components encode (see
``bitbots_rl_motion.handlers.command_handler.CommandHandler``):

* a square pad for the linear velocity, seen from above in the ROS body frame
  (``linear.x`` forward / up, ``linear.y`` left / left),
* a horizontal bar around a zero baseline for the angular velocity
  (``angular.z``), flipped like the pad so that turning left grows to the left,
  which is why both value axes run from positive on the left to negative on the
  right,
* a walking / standing radio group, where standing is selected while any of
  ``linear.z``, ``angular.x`` or ``angular.y`` is non-zero. The velocity marks
  turn red in that case because the runner ignores them then.

Messages are held with a zero-order hold onto a fixed frame grid, which is what
a subscriber sees between two commands. ``--lead-in`` prepends a stretch of
standing before the first message, for bags that open mid-command.
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import numpy as np
import rosbag2_py
from geometry_msgs.msg import Twist
from matplotlib import pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Ellipse, FancyBboxPatch, PathPatch
from matplotlib.path import Path as MplPath
from rclpy.serialization import deserialize_message

TWIST_TYPE = "geometry_msgs/msg/Twist"

# The twist held during a ``--lead-in``: no velocity, and the full-stop encoding
# the teleop and the HCM use (``angular.x = -1``), which reads as a stand request.
STAND_TWIST = (0.0, 0.0, 0.0, -1.0, 0.0, 0.0)

# Palette, stepped for a white chart surface. Blue carries every velocity mark
# because they all describe one entity (the command); the reserved critical red
# is only used for the stand state, always together with a label.
SURFACE = "#ffffff"
PAGE = "#ffffff"
INK = "#0b0b0b"
INK_SECONDARY = "#52514e"
INK_MUTED = "#898781"
GRID = "#e1e0d9"
BASELINE = "#c3c2b7"
SERIES = "#2a78d6"
CRITICAL = "#d03b3b"


# Layout in pixels, measured from the bottom left. The figure size is derived
# from it rather than fixed, so the square pad, the rotation bar and the radio
# group fill the frame instead of sitting inside wide empty margins.
DPI = 100
PAD_SIZE = 640  # side of the square linear velocity pad
BAR_HEIGHT = 54
CAPTION_HEIGHT = 56  # a caption above an axes
TICK_GAP = 56  # tick labels below an axes, plus the gap to whatever follows
RADIO_HEIGHT = 80
MARGIN_LEFT, MARGIN_RIGHT = 72, 40
MARGIN_TOP, MARGIN_BOTTOM = 70, 24

# Font sizes. The allowances above are sized to hold text at these sizes, so
# both move together.
FONT_CAPTION = 26
FONT_TICK = 18
FONT_LABEL = 28

BAR_BOTTOM = MARGIN_BOTTOM + RADIO_HEIGHT + TICK_GAP
PAD_BOTTOM = BAR_BOTTOM + BAR_HEIGHT + CAPTION_HEIGHT + TICK_GAP


def _even(value: int) -> int:
    """Round up to an even number of pixels, which h264 needs for its frame size."""
    return value + value % 2


FIGURE_WIDTH = _even(MARGIN_LEFT + PAD_SIZE + MARGIN_RIGHT)
FIGURE_HEIGHT = _even(PAD_BOTTOM + PAD_SIZE + MARGIN_TOP)
FIGURE_SIZE = (FIGURE_WIDTH / DPI, FIGURE_HEIGHT / DPI)


def figure_rect(x: float, y: float, width: float, height: float):
    """Turn a pixel rectangle into the figure coordinates matplotlib wants."""
    return (x / FIGURE_WIDTH, y / FIGURE_HEIGHT, width / FIGURE_WIDTH, height / FIGURE_HEIGHT)


def bar_geometry(angular_limit: float):
    """Half height of the rotation bar and the radii of its rounded data end.

    The two radii differ because the bar's axes is far wider than it is tall;
    they are chosen so the rounded end looks circular on screen.
    """
    return 0.6, angular_limit * 0.018, 0.19


SANS = ["DejaVu Sans", "Noto Sans", "sans-serif"]
MONO = ["DejaVu Sans Mono", "monospace"]


def read_cmd_vel(bag: Path, topic: str, storage_id: str):
    """Read all twists of ``topic`` and return their times and components."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
        rosbag2_py.ConverterOptions("", ""),
    )

    available = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    if topic not in available:
        raise SystemExit(f"topic '{topic}' not in bag. Available topics: {', '.join(sorted(available))}")
    if available[topic] != TWIST_TYPE:
        raise SystemExit(f"topic '{topic}' has type {available[topic]}, expected {TWIST_TYPE}")

    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    stamps, twists = [], []
    while reader.has_next():
        _, data, stamp = reader.read_next()
        msg = deserialize_message(data, Twist)
        stamps.append(stamp)
        twists.append((msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z))

    if not twists:
        raise SystemExit(f"no messages on topic '{topic}'")

    stamps = np.asarray(stamps, dtype=np.int64)
    times = (stamps - stamps[0]) / 1e9
    return times, np.asarray(twists, dtype=float)


def nice_limit(value: float, fallback: float) -> float:
    """Round ``value`` up to a readable axis limit."""
    if not np.isfinite(value) or value <= 0.0:
        return fallback
    step = 10.0 ** np.floor(np.log10(value))
    for factor in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 7.5, 10.0):
        if value <= factor * step:
            return factor * step
    return 10.0 * step


def bar_path(value: float, half_height: float, radius_value: float, radius_cross: float) -> MplPath:
    """A horizontal bar from the zero baseline to ``value``, rounded at the data end.

    The baseline end stays square so the bar reads as anchored to zero.
    """
    sign = 1.0 if value >= 0.0 else -1.0
    scale = min(1.0, abs(value) * 0.5 / radius_value) if radius_value > 0.0 else 0.0
    radius_value, radius_cross = radius_value * scale, radius_cross * scale
    shoulder = value - sign * radius_value
    vertices = [
        (0.0, -half_height),
        (shoulder, -half_height),
        (value, -half_height),
        (value, -half_height + radius_cross),
        (value, half_height - radius_cross),
        (value, half_height),
        (shoulder, half_height),
        (0.0, half_height),
        (0.0, 0.0),
    ]
    codes = [
        MplPath.MOVETO,
        MplPath.LINETO,
        MplPath.CURVE3,
        MplPath.CURVE3,
        MplPath.LINETO,
        MplPath.CURVE3,
        MplPath.CURVE3,
        MplPath.LINETO,
        MplPath.CLOSEPOLY,
    ]
    return MplPath(vertices, codes)


def style_pad(ax, limit: float) -> None:
    """A top-down velocity pad: forward up, left left, hairline grid."""
    ax.set_xlim(limit, -limit)  # +y points left, so flip the screen axis
    ax.set_ylim(-limit, limit)
    ax.set_aspect("equal")
    ax.set_facecolor(SURFACE)
    for spine in ax.spines.values():
        spine.set_color(BASELINE)
        spine.set_linewidth(1.0)

    ticks = np.linspace(-limit, limit, 5)
    ax.set_xticks(ticks)
    ax.set_yticks(ticks)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.tick_params(colors=INK_MUTED, labelsize=FONT_TICK, length=0)
    for label in ax.get_xticklabels() + ax.get_yticklabels():
        label.set_fontfamily(MONO)
    ax.axhline(0.0, color=BASELINE, linewidth=1.0, zorder=1)
    ax.axvline(0.0, color=BASELINE, linewidth=1.0, zorder=1)

    ax.set_title("linear velocity [m/s]", color=INK, fontsize=FONT_CAPTION, fontfamily=SANS, pad=14, loc="left")


def style_bar(ax, limit: float) -> None:
    """The angular velocity bar: zero baseline in the middle, ccw to the left.

    The value axis is flipped like the pad's, so a left turn grows towards the
    screen left in both.
    """
    ax.set_xlim(limit, -limit)
    ax.set_ylim(-1.0, 1.0)
    ax.set_facecolor(SURFACE)
    for spine in ax.spines.values():
        spine.set_color(BASELINE)
        spine.set_linewidth(1.0)

    ax.set_yticks([])
    ax.set_xticks(np.linspace(-limit, limit, 5))
    ax.grid(True, axis="x", color=GRID, linewidth=0.8)
    ax.tick_params(colors=INK_MUTED, labelsize=FONT_TICK, length=0)
    for label in ax.get_xticklabels():
        label.set_fontfamily(MONO)
    ax.axvline(0.0, color=BASELINE, linewidth=1.4, zorder=3)

    ax.set_title("angular velocity [rad/s]", color=INK, fontsize=FONT_CAPTION, fontfamily=SANS, pad=14, loc="left")


def build_figure(linear_limit: float, angular_limit: float):
    """Create every artist once; the render loop only updates their data."""
    fig = plt.figure(figsize=FIGURE_SIZE, dpi=DPI, facecolor=PAGE)

    # The pad's box is square by construction, and the rotation bar below it
    # shares the pad's horizontal extent so both value axes line up.
    pad = fig.add_axes(figure_rect(MARGIN_LEFT, PAD_BOTTOM, PAD_SIZE, PAD_SIZE))
    style_pad(pad, linear_limit)
    bar = fig.add_axes(figure_rect(MARGIN_LEFT, BAR_BOTTOM, PAD_SIZE, BAR_HEIGHT))
    style_bar(bar, angular_limit)

    artists = {"fig": fig, "pad": pad, "bar": bar}

    # Pad: a fading trail of recent commands, the command vector, and its tip.
    artists["trail"] = pad.plot([], [], color=SERIES, linewidth=2.0, alpha=0.45, zorder=4)[0]
    artists["vector"] = pad.plot([0, 0], [0, 0], color=SERIES, linewidth=2.0, zorder=5)[0]
    artists["tip"] = pad.plot(
        [0],
        [0],
        marker="o",
        markersize=11,
        markerfacecolor=SERIES,
        markeredgecolor=SURFACE,
        markeredgewidth=2.0,
        zorder=6,
    )[0]

    # Bar: one patch whose path is rebuilt per frame.
    artists["bar_patch"] = PathPatch(
        bar_path(0.0, *bar_geometry(angular_limit)),
        facecolor=SERIES,
        edgecolor="none",
        zorder=2,
    )
    bar.add_patch(artists["bar_patch"])

    # State radio group, centred below the plots. Both options are formatted
    # alike; the red dot alone marks which one the current command selects, and
    # the group starts on the stand option, where the robot is before any
    # command arrives.
    group_width, group_height = 540, RADIO_HEIGHT - 4
    group_x = MARGIN_LEFT + (PAD_SIZE - group_width) / 2
    group_y = MARGIN_BOTTOM + 2
    box = figure_rect(group_x, group_y, group_width, group_height)
    fig.add_artist(
        FancyBboxPatch(
            box[:2],
            box[2],
            box[3],
            boxstyle="round,pad=0,rounding_size=0.012",
            facecolor=PAGE,
            edgecolor=BASELINE,
            linewidth=1.2,
            transform=fig.transFigure,
            zorder=2,
        )
    )
    artists["radio_dots"] = {}
    for key, label, offset in (("walking", "walking", 61), ("standing", "standing", 295)):
        center = ((group_x + offset) / FIGURE_WIDTH, (group_y + group_height / 2) / FIGURE_HEIGHT)
        for diameter, face, edge, is_dot in ((44, "none", INK_MUTED, False), (22, CRITICAL, "none", True)):
            mark = Ellipse(
                center,
                width=diameter / FIGURE_WIDTH,
                height=diameter / FIGURE_HEIGHT,
                facecolor=face,
                edgecolor=edge,
                linewidth=2.4,
                transform=fig.transFigure,
                zorder=4 if is_dot else 3,
                visible=not is_dot or key == "standing",
            )
            fig.add_artist(mark)
            if is_dot:
                artists["radio_dots"][key] = mark
        fig.text(
            (group_x + offset + 34) / FIGURE_WIDTH,
            center[1],
            label,
            color=INK,
            fontsize=FONT_LABEL,
            fontfamily=SANS,
            va="center",
        )

    return artists


def update(artists, twist, trail_xy, angular_limit: float) -> None:
    """Point every artist at the currently active command."""
    vx, vy, lz, ax_, ay, wz = twist
    standing = lz != 0.0 or ax_ != 0.0 or ay != 0.0
    color = CRITICAL if standing else SERIES

    artists["vector"].set_data([0.0, vy], [0.0, vx])
    artists["vector"].set_color(color)
    artists["tip"].set_data([vy], [vx])
    artists["tip"].set_markerfacecolor(color)
    artists["trail"].set_data(trail_xy[:, 1], trail_xy[:, 0])

    artists["bar_patch"].set_path(bar_path(wz, *bar_geometry(angular_limit)))
    artists["bar_patch"].set_facecolor(color)

    artists["radio_dots"]["standing"].set_visible(standing)
    artists["radio_dots"]["walking"].set_visible(not standing)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("bag", type=Path, help="rosbag directory or storage file")
    parser.add_argument("-o", "--output", type=Path, help="output mp4 (default: <bag name>_cmd_vel.mp4)")
    parser.add_argument("-t", "--topic", default="/cmd_vel", help="twist topic to visualize")
    parser.add_argument("--storage-id", default="", help="rosbag2 storage plugin (default: autodetect)")
    parser.add_argument("--fps", type=float, default=30.0, help="frame rate of the video")
    parser.add_argument("--linear-max", type=float, help="pad limit in m/s (default: rounded up from the data)")
    parser.add_argument("--angular-max", type=float, help="bar limit in rad/s (default: rounded up from the data)")
    parser.add_argument("--trail", type=float, default=1.5, help="seconds of command history on the pad, 0 disables")
    parser.add_argument(
        "--lead-in",
        type=float,
        default=5.0,
        help="seconds of standing to show before the first message, 0 disables",
    )
    args = parser.parse_args()

    times, twists = read_cmd_vel(args.bag, args.topic, args.storage_id)
    duration = float(times[-1])
    message_count, stands = len(times), int(np.count_nonzero(np.any(twists[:, (2, 3, 4)] != 0.0, axis=1)))

    linear_limit = args.linear_max or nice_limit(float(np.abs(twists[:, (0, 1)]).max()), 0.5)
    angular_limit = args.angular_max or nice_limit(float(np.abs(twists[:, 5]).max()), 1.0)

    if args.lead_in > 0.0:
        # Open on a standing robot, which is where it is before the first command
        # arrives. The synthetic twist uses the stack's usual full-stop encoding.
        times = np.concatenate(([-args.lead_in], times))
        twists = np.concatenate(([STAND_TWIST], twists))

    frame_count = max(int(round((duration + args.lead_in) * args.fps)) + 1, 1)
    frame_times = np.arange(frame_count) / args.fps - args.lead_in
    # Zero-order hold: every frame shows the most recent command, as a
    # subscriber would see it between two messages.
    frame_index = np.clip(np.searchsorted(times, frame_times, side="right") - 1, 0, len(times) - 1)
    trail_index = np.clip(np.searchsorted(times, frame_times - args.trail, side="right") - 1, 0, len(times) - 1)

    name = args.bag.resolve().name
    output = args.output or Path(f"{name}_cmd_vel.mp4")
    artists = build_figure(linear_limit, angular_limit)

    writer = FFMpegWriter(
        fps=args.fps,
        codec="libx264",
        extra_args=["-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium"],
        metadata={"title": f"{args.topic} of {name}"},
    )
    with writer.saving(artists["fig"], str(output), dpi=100):
        for frame, (index, start) in enumerate(zip(frame_index, trail_index, strict=True)):
            trail_xy = twists[start : index + 1, (0, 1)] if args.trail > 0.0 else np.empty((0, 2))
            update(artists, twists[index], trail_xy, angular_limit)
            writer.grab_frame(facecolor=PAGE)
            if frame % 100 == 0 or frame == frame_count - 1:
                print(f"\r{frame + 1}/{frame_count} frames", end="", flush=True)
    print()

    plt.close(artists["fig"])
    lead_in = f", {args.lead_in:g} s stand lead-in" if args.lead_in > 0.0 else ""
    print(
        f"wrote {output} · {message_count} messages, {duration:.2f} s{lead_in}, "
        f"{frame_count} frames @ {args.fps:g} fps, {stands} stand requests"
    )


if __name__ == "__main__":
    main()
