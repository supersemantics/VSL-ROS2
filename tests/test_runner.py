import asyncio
import threading
import time

import pytest

from conftest import E_STOP, Twist, finite_speed_invariant, speed_headroom_gate
from vsl_core.constructs import Invariant, PreNode
from vsl_core.exceptions import AutomationDeniedException, InvariantViolation
from vsl_core.governance import GovernanceAuthority, HumanAuthorisedTransition
from vsl_core.identity import Evidence
from vsl_core.metrics import GammaEstimate

from vsl_ros2 import GateRunner, ROS2Adapter, TerminalLatch, VSLGateBlocked


@pytest.fixture
def runner():
    r = GateRunner(timeout_sec=0.5)
    yield r
    r.close()


def _transition() -> HumanAuthorisedTransition:
    authority = GovernanceAuthority(name="Safety officer", escalation_contact="safety@example.test")
    evidence = Evidence(
        root_cause_analysis="Planner emitted NaN after a localisation reset.",
        specification_update_proposal="Reject commands until localisation reports healthy.",
    )
    return HumanAuthorisedTransition.authorise(authority, authorised_by="A. Operator", evidence=evidence)


def test_allows(runner):
    runner.check(speed_headroom_gate(), Twist(0.5))


def test_denial_is_blocked_with_the_denial(runner):
    with pytest.raises(VSLGateBlocked) as info:
        runner.check(speed_headroom_gate(), Twist(2.0), target="/cmd_vel")
    blocked = info.value
    assert isinstance(blocked.denial, AutomationDeniedException)
    assert blocked.error is None and blocked.target == "/cmd_vel"
    assert "speed-headroom" in str(blocked)


def test_chain_stops_at_first_denial(runner):
    calls = []

    async def second(_):
        calls.append("second")

    with pytest.raises(VSLGateBlocked) as info:
        runner.check([finite_speed_invariant(), second], Twist(float("nan")))
    assert isinstance(info.value.denial, InvariantViolation)
    assert info.value.terminal_state_name == E_STOP.name
    assert calls == []


def test_gate_error_fails_closed(runner):
    async def broken(_):
        raise RuntimeError("lidar driver gone")

    with pytest.raises(VSLGateBlocked) as info:
        runner.check(broken, Twist(0.1))
    assert isinstance(info.value.error, RuntimeError) and info.value.denial is None
    assert info.value.__cause__ is info.value.error


@pytest.mark.parametrize("value", ["false", "", 0, 1, None, [], {}, [True]])
def test_non_boolean_invariant_is_evaluation_error_and_trips_the_latch(runner, value):
    async def rule(_):
        return value

    calls = []

    async def action_gate(_):
        calls.append("ran")

    gate = ROS2Adapter().compile_invariant(Invariant(name="strict", description="d", rule=rule, on_violation=E_STOP))
    latch = TerminalLatch()
    with pytest.raises(VSLGateBlocked) as info:
        runner.check([gate, action_gate], None, latch=latch)
    assert isinstance(info.value.error, TypeError)
    assert info.value.__cause__ is info.value.error
    assert info.value.denial is None and calls == []
    assert latch.terminal_state_name == E_STOP.name and latch.tripped_by.invariant_name == "strict"
    with pytest.raises(VSLGateBlocked) as held:
        runner.check(action_gate, None, latch=latch)     # a good message afterwards does not free the robot
    assert held.value.latched and calls == []


def test_non_boolean_invariant_without_a_terminal_state_does_not_trip_the_latch(runner):
    async def rule(_):
        return None

    latch = TerminalLatch()
    with pytest.raises(VSLGateBlocked):
        runner.check(ROS2Adapter().compile_invariant(Invariant(name="soft", description="d", rule=rule)), None, latch=latch)
    assert not latch.tripped


def test_the_hold_after_an_invalid_result_survives_a_restart(runner, tmp_path):
    async def rule(_):
        return None

    gate = ROS2Adapter().compile_invariant(Invariant(name="strict", description="d", rule=rule, on_violation=E_STOP))
    with pytest.raises(VSLGateBlocked):
        runner.check(gate, None, latch=TerminalLatch(state_path=tmp_path / "latch.json"))
    assert TerminalLatch(state_path=tmp_path / "latch.json").terminal_state_name == E_STOP.name


@pytest.mark.parametrize("allowed", [True, False])
def test_numpy_booleans_are_real_answers(runner, allowed):
    np = pytest.importorskip("numpy")

    async def rule(_):
        return np.all(np.array([1.0, 2.0]) > (0.5 if allowed else 1.5))

    gate = ROS2Adapter().compile_invariant(Invariant(name="clear", description="d", rule=rule, on_violation=E_STOP))
    latch = TerminalLatch()
    if allowed:
        runner.check(gate, None, latch=latch)
    else:
        with pytest.raises(VSLGateBlocked) as info:
            runner.check(gate, None, latch=latch)
        assert isinstance(info.value.denial, InvariantViolation)
    assert latch.tripped is not allowed


@pytest.mark.parametrize("value", [None, True, 5, "safe", []])
def test_invalid_monitor_result_is_evaluation_error(runner, value):
    async def monitor(_):
        return value

    gate = ROS2Adapter().compile_pre_node(PreNode(name="strict", description="d", monitor=monitor))
    with pytest.raises(VSLGateBlocked) as info:
        runner.check(gate, None)
    assert isinstance(info.value.error, TypeError)
    assert info.value.__cause__ is info.value.error and info.value.denial is None


def test_non_boolean_sufficiency_is_evaluation_error(runner):
    class InvalidEstimate(GammaEstimate):
        def sufficient(self, threshold=1.1):
            return "yes"

    async def monitor(_):
        return InvalidEstimate(gamma_hat=2)

    gate = ROS2Adapter().compile_pre_node(PreNode(name="strict", description="d", monitor=monitor))
    with pytest.raises(VSLGateBlocked) as info:
        runner.check(gate, None)
    assert isinstance(info.value.error, TypeError)
    assert info.value.__cause__ is info.value.error and info.value.denial is None


@pytest.mark.parametrize("speed", [0.91, 1.0, 3.0])
def test_speed_with_insufficient_margin_is_denied(runner, speed):
    with pytest.raises(VSLGateBlocked) as info:
        runner.check(speed_headroom_gate(), Twist(speed))
    assert isinstance(info.value.denial, AutomationDeniedException)
    assert info.value.error is None and info.value.__cause__ is info.value.denial


@pytest.mark.parametrize("speed", [float("nan"), float("inf"), -float("inf")])
def test_invalid_speed_is_never_allowed(runner, speed):
    with pytest.raises(VSLGateBlocked):
        runner.check([finite_speed_invariant(), speed_headroom_gate()], Twist(speed))


def test_timeout_fails_closed(runner):
    async def hung(_):
        await asyncio.sleep(5)

    start = time.monotonic()
    with pytest.raises(VSLGateBlocked, match="did not decide"):
        runner.check(hung, Twist(0.1), timeout_sec=0.1)
    assert time.monotonic() - start < 1.0


def test_extraction_error_fails_closed(runner):
    with pytest.raises(VSLGateBlocked, match="could not extract"):
        runner.evaluate(speed_headroom_gate(), {"no": "twist"}, lambda raw: raw["linear"])


def test_gate_reused_across_threads(runner):
    gate = speed_headroom_gate()
    results = []

    def worker(speed):
        try:
            runner.check(gate, Twist(speed))
            results.append((speed, True))
        except VSLGateBlocked:
            results.append((speed, False))

    threads = [threading.Thread(target=worker, args=(s,)) for s in (0.2, 3.0, 0.4, 5.0) * 5]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert all(ok == (speed < 1.0) for speed, ok in results) and len(results) == 20


def test_latch_trips_on_terminal_invariant_and_blocks_everything(runner):
    latch = TerminalLatch()
    ran = []

    async def tracking(_):
        ran.append(1)

    with pytest.raises(VSLGateBlocked):
        runner.check(finite_speed_invariant(), Twist(float("inf")), latch=latch)
    assert latch.tripped and latch.terminal_state_name == E_STOP.name

    with pytest.raises(VSLGateBlocked) as info:
        runner.check(tracking, Twist(0.0), latch=latch)
    assert info.value.latched and ran == []

    latch.release(_transition())
    runner.check(tracking, Twist(0.0), latch=latch)
    assert ran == [1] and len(latch.releases) == 1


def test_invariant_without_terminal_state_does_not_latch(runner):
    latch = TerminalLatch()
    with pytest.raises(VSLGateBlocked):
        runner.check(finite_speed_invariant(on_violation=None), Twist(float("nan")), latch=latch)
    assert not latch.tripped


def test_prenode_denial_does_not_latch(runner):
    latch = TerminalLatch()
    with pytest.raises(VSLGateBlocked):
        runner.check(speed_headroom_gate(), Twist(9.0), latch=latch)
    assert not latch.tripped


def test_latch_release_requires_a_human_authorised_transition():
    latch = TerminalLatch()
    with pytest.raises(ValueError):
        latch.release(_transition())  # not tripped
    latch.trip(InvariantViolation(reason="r", identity_key="k", invariant_name="i", terminal_state_name="t"))
    with pytest.raises(TypeError):
        latch.release("ok")  # type: ignore[arg-type]
    assert latch.tripped


def test_bad_arguments():
    with pytest.raises(ValueError):
        GateRunner(timeout_sec=0)
    with pytest.raises(ValueError):
        GateRunner().check([], None)
    with pytest.raises(TypeError):
        GateRunner().check([object()], None)


def test_runner_restarts_after_close(runner):
    runner.check(speed_headroom_gate(), Twist(0.1))
    runner.close()
    runner.check(speed_headroom_gate(), Twist(0.1))
