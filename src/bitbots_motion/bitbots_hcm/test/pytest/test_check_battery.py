from types import SimpleNamespace
from unittest.mock import MagicMock

from bitbots_hcm.hcm_dsd.decisions.check_hardware import CheckBattery
from rclpy.time import Time

S = 10**9


class FakeNode:
    def __init__(self):
        self.t = 0
        self.logger = MagicMock()

    def get_clock(self):
        return SimpleNamespace(now=lambda: Time(nanoseconds=self.t))

    def get_logger(self):
        return self.logger


def make(sim=False):
    node = FakeNode()
    bb = SimpleNamespace(
        node=node,
        simulation_active=sim,
        visualization_active=False,
        start_time=Time(nanoseconds=0),
        battery_voltage_threshold=18.0,
        battery_debounce_time=5.0,
        battery_timeout=5.0,
        battery_voltage=None,
        battery_last_msg_time=None,
    )
    return CheckBattery(bb, None, {}), bb, node


def receive(bb, node, volt):
    bb.battery_voltage = volt
    bb.battery_last_msg_time = Time(nanoseconds=node.t)


def test_no_data_is_okay_but_warns_after_grace():
    check, bb, node = make()
    assert check.perform() == "OKAY"
    node.logger.warn.assert_not_called()  # still within startup grace
    node.t = 6 * S
    assert check.perform() == "OKAY"
    node.logger.warn.assert_called_once()


def test_low_voltage_after_debounce():
    check, bb, node = make()
    receive(bb, node, 24.0)
    assert check.perform() == "OKAY"
    for t in range(1, 8):
        node.t = t * S
        receive(bb, node, 17.0)
        result = check.perform()
    assert result == "LOW"


def test_stale_low_voltage_does_not_stay_low_silently():
    check, bb, node = make()
    receive(bb, node, 17.0)
    node.t = 20 * S  # power_node died, last value is stale
    assert check.perform() == "OKAY"
    node.logger.warn.assert_called_once()


def test_simulation_ignores_battery():
    check, bb, node = make(sim=True)
    node.t = 60 * S
    assert check.perform() == "OKAY"
    node.logger.warn.assert_not_called()
