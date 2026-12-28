"""Offline regressions using the real RAX/ASPIRE Runtime and synthetic public IO.

No ROS node, simulator, robot driver, model service or local Agent is launched.
Synthetic fixtures verify lifecycle contracts, not physical task success.
"""
from pathlib import Path
import json
import os
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent / "robot-skill-runtime")]
from task_harness import TaskHarness, TaskStateError
from robot_runtime import RobotContext, ConditionSample


class PublicReplay:
    def __init__(self, epoch="offline-replay"):
        self.current = {"epoch": epoch, "stamp_ns": 1_000_000_000,
                        "clock_stamp_ns": 1_000_000_000, "fresh": True, "health": "ok"}
        self.closed = False

    def snapshot(self):
        return dict(self.current)

    def advance(self, delta=20_000_000):
        self.current["stamp_ns"] += delta
        self.current["clock_stamp_ns"] = self.current["stamp_ns"]
        return self.snapshot()

    def close(self):
        self.closed = True
        return {"control_disabled": True, "hold_confirmed": True}


class Lifecycle(unittest.TestCase):
    def setUp(self):
        parent = os.environ.get("ROBOT_HARNESS_TEST_TMP")
        self.temp = tempfile.TemporaryDirectory(prefix="harness-test-", dir=parent)
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.proof = self.folder / "public-fixture.json"
        self.proof.write_text(json.dumps({"fixture": "synthetic public feedback"}))
        self.backend = PublicReplay()
        self.ctx = RobotContext(self.folder / "trace", monotonic=lambda: 0.)
        self.ctx.bind(self.backend)
        self.addCleanup(self.ctx.close)
        self.h = TaskHarness(self.folder / "state.json", goal="Transfer the sample and stop safely.",
                             task_id="offline-regression", evidence_roots=[self.folder])
        self.h.attach(self.ctx)
        self.calls = 0

    def good_action(self, context):
        self.calls += 1
        self.backend.advance()
        return {"status": "reached"}

    def bad_action(self, context):
        raise RuntimeError("synthetic local controller fault")

    def confirmed_recovery(self, context):
        self.backend.advance()
        context.refresh()
        return context.confirm_recovery(lambda obs: ConditionSample(
            "valid", obs["stamp_ns"], "new synthetic public recovery evidence"))

    def goal(self, goal, observation):
        return {"satisfied": True, "epoch": observation["epoch"],
                "source_stamp_ns": observation["stamp_ns"],
                "evidence": [str(self.proof)], "reason": "synthetic goal verifier"}

    def stop(self):
        def stop_control():
            self.backend.advance()
            return {"control_disabled": True, "hold_confirmed": True}
        return self.h.stop_session(
            stop=stop_control,
            verify_physical=lambda: {"confirmed": True, "epoch": self.backend.current["epoch"],
                                     "source_stamp_ns": self.backend.current["stamp_ns"],
                                     "evidence": [str(self.proof)]},
            close_driver=lambda: {"closed": True, "evidence": [str(self.proof)]},
            reason="synthetic stop receipt", verify_goal=self.goal)

    def call(self, name, key):
        return self.h.call(name, decision_id=key, rationale="offline test decision")

    def test_failed_call_keeps_goal_and_requires_new_decision(self):
        self.h.register("act", lambda _: {"status": "retryable_failure", "reason": "obstacle"},
                        role="act")
        result = self.call("act", "failure-1")
        self.assertFalse(result["ok"])
        self.assertEqual(self.h.packet()["task_status"], "active")
        self.assertEqual(self.h.packet()["next_required"], "agent_decision")
        self.assertEqual(self.h.packet()["feedback"]["result"]["reason"], "obstacle")
        with self.assertRaises(TaskStateError):
            self.h.finish_task()

    def test_normal_return_is_not_goal_evidence(self):
        self.h.register("act", lambda _: {"done": True}, role="act")
        self.assertEqual(self.call("act", "normal-return")["status"], "unconfirmed")
        with self.assertRaises(TaskStateError):
            self.h.finish_task()

    def test_session_stop_does_not_finish_and_resume_preserves_goal(self):
        self.stop()
        self.assertEqual(self.h.state["task_status"], "active")
        reopened = TaskHarness(self.h.path, evidence_roots=[self.folder])
        self.assertEqual(reopened.packet()["goal"], self.h.state["goal"])
        self.assertEqual(reopened.packet()["session"]["status"], "stopped")
        with self.assertRaises(TaskStateError):
            TaskHarness(self.h.path, goal="replace the task", evidence_roots=[self.folder])
        backend2 = PublicReplay("second-replay-session")
        ctx2 = RobotContext(self.folder / "trace2", monotonic=lambda: 0.)
        ctx2.bind(backend2)
        self.addCleanup(ctx2.close)
        reopened.attach(ctx2)
        self.assertEqual(reopened.state["task_status"], "active")
        self.assertEqual(len(reopened.state["sessions"]), 2)

    def test_recovery_requires_new_runtime_confirmation(self):
        self.h.register("fault", self.bad_action, role="act")
        self.h.register("act", self.good_action, role="act")
        self.h.register("weak_recovery", lambda _: {"status": "reached"}, role="recover", motion=False)
        self.h.register("fresh_recovery", self.confirmed_recovery, role="recover", motion=False)
        self.assertEqual(self.call("fault", "fault")["status"], "stop_unconfirmed")
        self.assertTrue(self.ctx.status()["recovery_required"])
        self.assertEqual(self.call("act", "gated-act")["status"], "blocked")
        self.assertEqual(self.calls, 0)
        self.assertEqual(self.call("weak_recovery", "weak")["status"], "stop_unconfirmed")
        old = self.backend.current["stamp_ns"]
        self.assertFalse(self.ctx.confirm_recovery(
            lambda _: ConditionSample("valid", old, "old evidence"))["ok"])
        self.assertTrue(self.call("fresh_recovery", "fresh")["ok"])
        self.assertFalse(self.ctx.status()["recovery_required"])
        self.assertTrue(self.call("act", "after-recovery")["ok"])
        self.assertEqual(self.calls, 1)

    def test_stable_decision_id_never_duplicates_effect(self):
        self.h.register("act", self.good_action, role="act")
        first = self.call("act", "same")
        second = self.call("act", "same")
        self.assertEqual(first["status"], second["status"])
        self.assertEqual(self.calls, 1)
        with self.assertRaises(TaskStateError):
            self.h.call("act", decision_id="same", rationale="changed",
                        arguments={"different": True})

    def test_uncertain_effect_is_reconciled_before_resending(self):
        def interrupted(_):
            self.calls += 1
            raise KeyboardInterrupt("synthetic host interruption")
        self.h.register("interrupted", interrupted, role="act")
        self.h.register("observe", lambda _: {"status": "reached"}, role="observe")
        with self.assertRaises(KeyboardInterrupt):
            self.call("interrupted", "uncertain")
        self.assertEqual(self.h.packet()["unresolved_calls"], ["uncertain"])
        with self.assertRaises(TaskStateError):
            self.call("interrupted", "uncertain")
        self.call("observe", "fresh-observation")
        self.assertEqual(self.h.packet()["unresolved_calls"], ["uncertain"])
        self.h.reconcile("uncertain", {"ok": False, "status": "retryable_failure",
                         "reason": "observed incomplete effect"}, evidence_refs=[self.proof])
        self.assertEqual(self.h.packet()["unresolved_calls"], [])
        self.assertEqual(self.calls, 1)

    def test_fact_expiry_epoch_and_condition_latch(self):
        flag = {"valid": True}
        self.ctx.watch("held", lambda obs: ConditionSample(
            "valid" if flag["valid"] else "unknown", obs["stamp_ns"], "synthetic touch"),
            max_age_s=.5, max_wall_age_s=.5)
        stamp = self.backend.current["stamp_ns"]
        self.h.remember("held", True, source_stamp_ns=stamp, max_age_s=.3,
                        evidence_refs=[self.proof], requires=["held"])
        self.assertIn("held", self.h.packet()["valid_facts"])
        flag["valid"] = False
        self.h.packet()
        flag["valid"] = True
        self.assertIn("held", self.h.packet()["invalid_facts"])
        self.ctx.revalidate("held")
        self.assertIn("held", self.h.packet()["valid_facts"])
        self.backend.advance(400_000_000)
        self.assertIn("held", self.h.packet()["invalid_facts"])
        self.backend.current["epoch"] = "new-clock-epoch"
        self.assertIn("held", self.h.packet()["invalid_facts"])

    def test_goal_rejects_normal_return_stale_or_wrong_epoch(self):
        now = self.backend.current["stamp_ns"]
        for value in (
            {"done": True},
            {"satisfied": True, "epoch": "different", "source_stamp_ns": now},
            {"satisfied": True, "epoch": "offline-replay", "source_stamp_ns": 1},
            {"satisfied": 1, "epoch": "offline-replay", "source_stamp_ns": now},
        ):
            value["evidence"] = [str(self.proof)]
            self.assertFalse(self.h.check_goal(lambda *_: value)["accepted"])

    def test_goal_requires_separate_stop_and_later_actions_invalidate(self):
        self.assertTrue(self.h.check_goal(self.goal)["accepted"])
        with self.assertRaises(TaskStateError):
            self.h.finish_task()
        self.h.register("act", self.good_action, role="act")
        self.call("act", "new-effect")
        self.assertIsNone(self.h.state["goal_check"])
        self.h.check_goal(self.goal)
        self.stop()
        self.assertEqual(self.h.finish_task()["task_status"], "succeeded")

    def test_known_safety_failure_cannot_be_erased(self):
        def unsafe(goal, observation):
            return dict(self.goal(goal, observation), process_safe=False)
        def safe(goal, observation):
            return dict(self.goal(goal, observation), process_safe=True)
        self.h.check_goal(unsafe)
        self.h.check_goal(safe)
        self.stop()
        self.assertIs(self.h.finish_task()["process_safe"], False)

    def test_missing_host_is_needs_agent_not_completed(self):
        self.assertEqual(self.h.drive(None)["status"], "needs_agent")
        self.assertEqual(self.h.state["task_status"], "active")
        self.assertEqual(self.calls, 0)

    def test_ordinary_failure_is_not_external_boundary(self):
        with self.assertRaises(ValueError):
            self.h.suspend(kind="technical_failure", reason="retry failed",
                           evidence_refs=[self.proof])

    def test_scripted_host_loop_reaches_recovery_and_reexecution(self):
        self.h.register("fault", self.bad_action, role="act")
        self.h.register("observe", lambda _: {"status": "reached"}, role="observe")
        self.h.register("recover", self.confirmed_recovery, role="recover", motion=False)
        self.h.register("act", self.good_action, role="act")
        decisions = iter([
            {"kind": "call", "entry": "fault", "id": "loop-fault", "rationale": "fixture"},
            {"kind": "call", "entry": "observe", "id": "loop-observe", "rationale": "new evidence"},
            {"kind": "call", "entry": "recover", "id": "loop-recover", "rationale": "public recovery"},
            {"kind": "call", "entry": "act", "id": "loop-retry", "rationale": "confirmed recovery"},
            {"kind": "check_goal"}, {"kind": "stop_session", "reason": "fixture complete"},
            {"kind": "finish_task"},
        ])
        seen = []
        def host(packet):
            seen.append(packet)
            return next(decisions)
        result = self.h.drive(host, verify_goal=self.goal,
                              stop_session=lambda *_: self.stop())
        self.assertEqual(result["task_status"], "succeeded")
        self.assertEqual(len(seen), 7)
        self.assertEqual(seen[1]["feedback"]["result"]["status"], "stop_unconfirmed")
        self.assertEqual(self.calls, 1)

    def test_preexisting_writer_requires_reconciliation(self):
        stale = TaskHarness(self.h.path, evidence_roots=[self.folder])
        self.h.gap("retention", "synthetic feedback", evidence_refs=[self.proof])
        with self.assertRaises(TaskStateError):
            stale.gap("planning", "stale update", evidence_refs=[self.proof])

    def test_unknown_driver_close_cannot_complete(self):
        self.h.check_goal(self.goal)
        snap = self.backend.snapshot()
        report = self.h.stop_session(
            stop=lambda: {"control_disabled": True, "hold_confirmed": True},
            verify_physical=lambda: {"confirmed": True, "epoch": snap["epoch"],
                                     "source_stamp_ns": snap["stamp_ns"],
                                     "evidence": [str(self.proof)]},
            close_driver=lambda: {"done": True}, reason="unknown driver result")
        self.assertFalse(report["checks"]["driver_closed"])
        with self.assertRaises(TaskStateError):
            self.h.finish_task()

    def test_slow_verifier_is_checked_against_new_clock(self):
        def slow(goal, observation):
            value = self.goal(goal, observation)
            self.backend.advance(800_000_000)
            return value
        self.assertFalse(self.h.check_goal(slow)["accepted"])

    def test_historical_goal_cannot_replace_final_stop_verification(self):
        self.h.check_goal(self.goal)
        def stop_control():
            self.backend.advance()
            return {"control_disabled": True, "hold_confirmed": True}
        report = self.h.stop_session(
            stop=stop_control,
            verify_physical=lambda: {"confirmed": True, "epoch": self.backend.current["epoch"],
                                     "source_stamp_ns": self.backend.current["stamp_ns"],
                                     "evidence": [str(self.proof)]},
            close_driver=lambda: {"closed": True, "evidence": [str(self.proof)]},
            reason="stop without a new goal verification")
        self.assertTrue(report["checks"]["driver_closed"])
        with self.assertRaises(TaskStateError):
            self.h.finish_task()

    def test_runtime_shutdown_failure_is_not_masked_by_driver_exit(self):
        old_close = self.backend.close
        self.backend.close = lambda: {"control_disabled": False, "hold_confirmed": False,
                                      "status": "stop_unconfirmed"}
        report = self.stop()
        self.assertFalse(report["runtime_closed"])
        self.assertIsNone(report["driver"])
        self.assertEqual(self.h.session["status"], "stop_unconfirmed")
        self.backend.close = old_close

    def test_old_physical_receipt_is_not_a_stop_observation(self):
        report = self.h.stop_session(
            stop=lambda: {"control_disabled": True, "hold_confirmed": True},
            verify_physical=lambda: {"confirmed": True},
            close_driver=lambda: {"closed": True, "evidence": [str(self.proof)]},
            reason="missing public physical evidence")
        self.assertFalse(report["checks"]["physical_stability_confirmed"])
        self.assertIsNone(report["driver"])

    def test_real_boundary_gates_execution_until_explicit_resolution(self):
        self.stop()
        self.h.suspend(kind="permission", reason="synthetic authorization boundary",
                       evidence_refs=[self.proof])
        self.assertEqual(self.h.drive(lambda _: self.fail("host must not be called"))["status"],
                         "suspended")
        other = PublicReplay("resume-test")
        context = RobotContext(self.folder / "resume-trace", monotonic=lambda: 0.)
        context.bind(other)
        self.addCleanup(context.close)
        with self.assertRaises(TaskStateError):
            self.h.attach(context)
        self.h.resume_boundary(reason="synthetic new authorization", evidence_refs=[self.proof])
        self.h.attach(context)
        self.assertEqual(self.h.packet()["next_required"], "agent_decision")

    def test_invalid_agent_choice_is_feedback_for_next_decision(self):
        packets = []
        def host(packet):
            packets.append(packet)
            if len(packets) == 1:
                return {"kind": "finish_task"}
            return None
        self.assertEqual(self.h.drive(host)["status"], "needs_agent")
        self.assertEqual(len(packets), 2)
        self.assertEqual(packets[1]["feedback"]["result"]["status"], "decision_rejected")
        self.assertEqual(self.h.state["task_status"], "active")

    def test_recovery_that_moves_keeps_runtime_motion_gates(self):
        self.h.register("fault", self.bad_action, role="act")
        self.h.register("moving_recovery", self.good_action, role="recover", motion=True)
        self.call("fault", "fault-before-moving-recovery")
        self.assertEqual(self.call("moving_recovery", "unsafe-recovery")["status"], "blocked")
        self.assertEqual(self.calls, 0)

    def test_slow_goal_cannot_preserve_old_physical_stability(self):
        def stop_control():
            self.backend.advance()
            return {"control_disabled": True, "hold_confirmed": True}
        def slow_current_goal(goal, observation):
            self.backend.advance(800_000_000)
            return self.goal(goal, self.backend.snapshot())
        report = self.h.stop_session(
            stop=stop_control,
            verify_physical=lambda: {"confirmed": True, "epoch": self.backend.current["epoch"],
                                     "source_stamp_ns": self.backend.current["stamp_ns"],
                                     "evidence": [str(self.proof)]},
            close_driver=lambda: {"closed": True, "evidence": [str(self.proof)]},
            reason="slow goal verifier", verify_goal=slow_current_goal)
        self.assertFalse(report["checks"]["physical_stability_confirmed"])
        self.assertFalse(report["runtime_closed"])
        self.assertIsNone(report["driver"])
        with self.assertRaises(TaskStateError):
            self.h.finish_task()

    def test_nonmapping_agent_choice_is_recoverable_feedback(self):
        seen = []
        def host(packet):
            seen.append(packet)
            return ["invalid decision"] if len(seen) == 1 else None
        self.assertEqual(self.h.drive(host)["status"], "needs_agent")
        self.assertEqual(seen[1]["feedback"]["result"]["status"], "decision_rejected")


if __name__ == "__main__":
    unittest.main(verbosity=2)
