from pathlib import Path

import pytest
import yaml

FIELD_CONFIGS = sorted((Path(__file__).parents[1] / "config" / "fields").glob("*/config.yaml"))


@pytest.mark.parametrize("path", FIELD_CONFIGS, ids=lambda path: path.parent.name)
def test_dimensions_are_set_if_and_only_if_there_is_a_field(path):
    field = yaml.safe_load(path.read_text())["parameter_blackboard"]["ros__parameters"]["field"]

    assert isinstance(field["available"], bool)
    expected = {"available", "size", "markings", "goal"} if field["available"] else {"available"}
    assert set(field) == expected
