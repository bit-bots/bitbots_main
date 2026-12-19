import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from rclpy.executors import ExternalShutdownException

SCRIPT = Path(__file__).parents[1] / "scripts" / "publish_workspace_status.py"
spec = importlib.util.spec_from_file_location("publish_workspace_status", SCRIPT)
assert spec is not None and spec.loader is not None
publish_workspace_status = importlib.util.module_from_spec(spec)
spec.loader.exec_module(publish_workspace_status)
load_workspace_status = publish_workspace_status.load_workspace_status


def test_valid_file(tmp_path):
    content = json.dumps({"__WORKSPACE__": {"hash": "abc", "name": "Quick Fox"}})
    path = tmp_path / "workspace_status.json"
    path.write_text(content)
    assert load_workspace_status(str(path)) == (content, "Quick Fox")


def test_missing_file(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_workspace_status(str(tmp_path / "missing.json"))


@pytest.mark.parametrize(
    "content",
    [
        "",
        "{",
        "[]",
        "{}",
        '{"__WORKSPACE__": null}',
        '{"__WORKSPACE__": {}}',
        '{"__WORKSPACE__": {"name": 1}}',
        '{"__WORKSPACE__": {"name": " "}}',
    ],
)
def test_malformed_file(tmp_path, content):
    path = tmp_path / "workspace_status.json"
    path.write_text(content)
    with pytest.raises(ValueError):
        load_workspace_status(str(path))


@pytest.mark.parametrize("content", [None, "{"])
def test_publish_status_without_valid_file(tmp_path, content):
    path = tmp_path / "workspace_status.json"
    if content is not None:
        path.write_text(content)
    node = Mock(workspace_status_path=str(path))

    assert not publish_workspace_status.WorkspaceStatusPublisher.publish_status(node)

    node.create_publisher.assert_not_called()
    node.get_logger().error.assert_called_once()
    assert str(path) in node.get_logger().error.call_args.args[0]


def test_publish_status_with_valid_file(tmp_path, monkeypatch):
    content = json.dumps({"__WORKSPACE__": {"hash": "abc", "name": "Quick Fox"}})
    path = tmp_path / "workspace_status.json"
    path.write_text(content)
    speak = Mock()
    monkeypatch.setattr(publish_workspace_status, "speak", speak)
    node = Mock(workspace_status_path=str(path))

    assert publish_workspace_status.WorkspaceStatusPublisher.publish_status(node)

    node.pub.publish.assert_called_once()
    assert node.pub.publish.call_args.args[0].data == content
    speak.assert_called_once()
    assert "Quick Fox" in speak.call_args.args[0]


@pytest.mark.parametrize("published", [True, False])
def test_main_exits_cleanly(monkeypatch, published):
    node = Mock()
    node.publish_status.return_value = published
    rclpy = Mock()
    rclpy.spin.side_effect = ExternalShutdownException()
    monkeypatch.setattr(publish_workspace_status, "WorkspaceStatusPublisher", Mock(return_value=node))
    monkeypatch.setattr(publish_workspace_status, "rclpy", rclpy)

    publish_workspace_status.main()

    assert rclpy.spin.called == published
    node.destroy_node.assert_called_once()
    rclpy.try_shutdown.assert_called_once()
