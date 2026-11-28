import importlib.util
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
from paramiko import AgentKey, Message

_MISC_PATH = Path(__file__).resolve().parents[1] / "misc.py"
_SPEC = importlib.util.spec_from_file_location("deploy_misc", _MISC_PATH)
assert _SPEC is not None
assert _SPEC.loader is not None
misc = importlib.util.module_from_spec(_SPEC)
sys.modules["deploy_misc"] = misc
_SPEC.loader.exec_module(misc)


@pytest.fixture
def known_targets(monkeypatch):
    targets = {
        "172.20.1.11": {"hostname": "kalliope", "robot_name": "Kalliope"},
        "10.0.6.1": {"hostname": "kalliope", "robot_name": "Kalliope"},
        "10.1.24.125": {"hostname": "kalliope", "robot_name": "Kalliope"},
        "172.20.1.12": {"hostname": "mickey", "robot_name": "mickey"},
    }
    monkeypatch.setattr(misc, "KNOWN_TARGETS", targets)
    return targets


def test_parse_targets_returns_all_ips_for_duplicate_hostname(known_targets):
    assert misc._parse_targets(["kalliope"]) == ["172.20.1.11", "10.0.6.1", "10.1.24.125"]


def test_parse_targets_returns_all_ips_for_duplicate_robot_name(known_targets):
    assert misc._parse_targets(["Kalliope"]) == ["172.20.1.11", "10.0.6.1", "10.1.24.125"]


def test_parse_targets_keeps_literal_ip_as_single_target(known_targets):
    assert misc._parse_targets(["10.0.6.1"]) == ["10.0.6.1"]


def test_parse_targets_does_not_duplicate_ip_when_hostname_and_robot_name_match(known_targets):
    assert misc._parse_targets(["mickey"]) == ["172.20.1.12"]


def test_parse_targets_exits_for_unknown_target(known_targets):
    with pytest.raises(SystemExit):
        misc._parse_targets(["unknown"])


def test_get_connections_uses_reachable_candidate_ip(monkeypatch):
    warnings = []
    infos = []
    monkeypatch.setattr(misc, "Connection", _fake_connection_factory(failing_hosts={"172.20.1.12"}))
    monkeypatch.setattr(misc.ThreadingGroup, "from_connections", lambda connections: list(connections))
    monkeypatch.setattr(misc, "print_warning", warnings.append)
    monkeypatch.setattr(misc, "print_info", infos.append)

    connections = misc._get_connections_from_target_candidates([("mickey", ["172.20.1.12", "10.0.6.2"])], user="nvidia")

    assert [connection.host for connection in connections] == ["10.0.6.2"]
    assert warnings == []
    assert infos == ["Connected to target 'mickey' via 10.0.6.2. Ignoring other candidate IPs: 172.20.1.12."]


def test_get_connections_tests_candidate_ips_in_parallel(monkeypatch):
    monkeypatch.setattr(
        misc,
        "Connection",
        _fake_connection_factory(
            failing_hosts={"172.20.1.12", "10.0.6.2"},
            failing_host_delay=0.2,
        ),
    )
    monkeypatch.setattr(misc.ThreadingGroup, "from_connections", lambda connections: list(connections))

    start_time = time.monotonic()
    connections = misc._get_connections_from_target_candidates(
        [("mickey", ["172.20.1.12", "10.0.6.2", "10.1.24.153"])], user="nvidia"
    )

    assert [connection.host for connection in connections] == ["10.1.24.153"]
    assert time.monotonic() - start_time < 0.35


def test_get_connections_warns_when_all_candidate_ips_fail(monkeypatch):
    warnings = []
    errors = []
    monkeypatch.setattr(misc, "Connection", _fake_connection_factory(failing_hosts={"172.20.1.12", "10.0.6.2"}))
    monkeypatch.setattr(misc.ThreadingGroup, "from_connections", lambda connections: list(connections))
    monkeypatch.setattr(misc, "print_warning", warnings.append)
    monkeypatch.setattr(misc, "print_error", errors.append)

    with pytest.raises(SystemExit):
        misc._get_connections_from_target_candidates([("mickey", ["172.20.1.12", "10.0.6.2"])], user="nvidia")

    assert len(warnings) == 1
    assert errors == ["Could not establish any connection to the given targets. Exiting..."]


def test_get_connections_continues_when_another_target_has_reachable_ip(monkeypatch):
    warnings = []
    monkeypatch.setattr(misc, "Connection", _fake_connection_factory(failing_hosts={"172.20.1.12", "10.0.6.2"}))
    monkeypatch.setattr(misc.ThreadingGroup, "from_connections", lambda connections: list(connections))
    monkeypatch.setattr(misc, "print_warning", warnings.append)

    connections = misc._get_connections_from_target_candidates(
        [
            ("mickey", ["172.20.1.12", "10.0.6.2"]),
            ("kalliope", ["172.20.1.11"]),
        ],
        user="nvidia",
    )

    assert [connection.host for connection in connections] == ["172.20.1.11"]
    assert len(warnings) == 1


def _fake_connection_factory(failing_hosts: set[str], failing_host_delay: float = 0.0):
    class FakeConnection:
        def __init__(self, host, user, connect_timeout):
            self.host = host
            self.user = user
            self.connect_timeout = connect_timeout
            self.closed = False
            self.client = SimpleNamespace(_agent=None)

        def open(self):
            if self.host in failing_hosts:
                if failing_host_delay:
                    time.sleep(failing_host_delay)
                raise TimeoutError("timed out")

        def run(self, command, hide):
            assert command == "hostname"
            return _FakeRunResult(stdout=f"{self.host}-hostname\n")

        def close(self):
            self.closed = True

    return FakeConnection


class _FakeRunResult:
    def __init__(self, stdout: str):
        self.stdout = stdout


def test_check_ssh_configuration_accepts_valid_configuration(monkeypatch):
    monkeypatch.setattr(
        misc.subprocess,
        "run",
        lambda *args, **kwargs: subprocess.CompletedProcess(args[0], returncode=0, stdout="configuration", stderr=""),
    )

    misc.check_ssh_configuration("bitbots", "robot")


def test_check_ssh_configuration_explains_unsafe_permissions(monkeypatch):
    config_path = "/home/user/.ssh/config"
    errors = []
    monkeypatch.setattr(
        misc.subprocess,
        "run",
        lambda *args, **kwargs: subprocess.CompletedProcess(
            args[0], returncode=255, stdout="", stderr=f"Bad owner or permissions on {config_path}\n"
        ),
    )
    monkeypatch.setattr(misc, "print_error", errors.append)

    with pytest.raises(subprocess.CalledProcessError):
        misc.check_ssh_configuration("bitbots", "robot")

    assert errors == [
        f"OpenSSH rejected the configuration file '{config_path}' because its owner or permissions are unsafe. "
        "Ensure that you own the file and remove write permissions for group and others, for example with "
        f"'chmod go-w {config_path}'."
    ]


def test_check_ssh_configuration_reports_other_errors(monkeypatch):
    errors = []
    monkeypatch.setattr(
        misc.subprocess,
        "run",
        lambda *args, **kwargs: subprocess.CompletedProcess(
            args[0], returncode=255, stdout="", stderr="Could not resolve hostname robot"
        ),
    )
    monkeypatch.setattr(misc, "print_error", errors.append)

    with pytest.raises(subprocess.CalledProcessError):
        misc.check_ssh_configuration("bitbots", "robot")

    assert errors == ["OpenSSH could not read the SSH configuration:\nCould not resolve hostname robot"]


def _agent_key(key_type: str, comment: str) -> AgentKey:
    public_key = Ed25519PrivateKey.generate().public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
    blob = Message()
    blob.add_string(key_type)
    blob.add_string(public_key)
    if key_type.startswith("sk-"):
        blob.add_string("ssh:")
    return AgentKey(agent=None, blob=blob.asbytes(), comment=comment)


def _agent_without_security_keys(monkeypatch, keys: tuple[AgentKey, ...]):
    # Do not talk to the developer's real SSH agent.
    monkeypatch.delenv("SSH_AUTH_SOCK", raising=False)
    monkeypatch.setattr(misc, "_warned_security_keys", set())
    agent = misc._AgentWithoutSecurityKeys()
    agent._keys = keys
    return agent


def test_agent_hides_security_keys_and_warns_once(monkeypatch):
    warnings = []
    monkeypatch.setattr(misc, "print_warning", warnings.append)
    security_key = _agent_key("sk-ssh-ed25519@openssh.com", "fido")
    regular_key = _agent_key("ssh-ed25519", "robots")
    agent = _agent_without_security_keys(monkeypatch, (security_key, regular_key))

    assert agent.get_keys() == (regular_key,)
    assert agent.get_keys() == (regular_key,)
    assert len(warnings) == 1
    assert "'fido' (sk-ssh-ed25519@openssh.com)" in warnings[0]


def test_agent_keeps_regular_keys_without_warning(monkeypatch):
    warnings = []
    monkeypatch.setattr(misc, "print_warning", warnings.append)
    regular_key = _agent_key("ssh-ed25519", "robots")
    agent = _agent_without_security_keys(monkeypatch, (regular_key,))

    assert agent.get_keys() == (regular_key,)
    assert warnings == []


def test_connections_use_agent_without_security_keys(monkeypatch):
    monkeypatch.delenv("SSH_AUTH_SOCK", raising=False)
    monkeypatch.setattr(misc, "Connection", _fake_connection_factory(failing_hosts=set()))
    monkeypatch.setattr(misc.ThreadingGroup, "from_connections", lambda connections: list(connections))

    connections = misc._get_connections_from_target_candidates([("mickey", ["172.20.1.12"])], user="nvidia")

    assert isinstance(connections[0].client._agent, misc._AgentWithoutSecurityKeys)
