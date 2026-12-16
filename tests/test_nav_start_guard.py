import pytest

from openmbot.nav.stack import Goal, NavStack, StackConfig


@pytest.mark.parametrize("old_sonar", [None, 0.5])
def test_forward_start_waits_for_current_sonar(old_sonar):
    stack = NavStack([Goal(2.0, 0.0)], StackConfig(initial_sweep=False))
    stack.on_odometry(1.0, 0.0, 0.0, 0.0)
    if old_sonar is not None:
        stack.on_sonar(old_sonar, None)

    assert stack.step(1.0) == (0.0, 0.0)
    assert stack.stops == {"stale sonar": 1}
    for now in (1.1, 1.3, 1.5):
        stack.on_odometry(now, 0.0, 0.0, 0.0)
        stack.on_sonar(now, None)  # a fresh no-echo report is valid sonar data
        assert stack.step(now) == (0.0, 0.0)
    stack.on_odometry(1.7, 0.0, 0.0, 0.0)
    stack.on_sonar(1.7, None)
    assert stack.step(1.7)[0] > 0.0
