"""Exercise the phase sequence without ROS initialization, publishers, or a robot."""

import os
import sys
import unittest
from contextlib import ExitStack
from pathlib import Path
from threading import Event
from types import SimpleNamespace as NS
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
import staged_nav as stage

sys.path.pop(0)


class Stages(unittest.TestCase):
    def trial(self):
        t = stage.Trial.__new__(stage.Trial)
        t.args = NS(leg_timeout=10, idle_timeout=1)
        t.armed = t.own_arm = False
        t.stop = Event()
        t.stdin_fd = None
        t.buffer = b""
        t.reason = ""
        t.number, t.planned, t.run_id = 1, [1.0, 2.0, 0.5], ""
        t.spin, t.log = Mock(), Mock()
        t.chassis = Mock(status="DISARMED: opaque_state_marker=2010;")

        def arm(value, tick):
            t.chassis.status = ("ARMED" if value else "DISARMED") + ": opaque_state_marker=2010;"
            return "ok"

        t.chassis.set_arm.side_effect = arm
        t.node = Mock()
        t.node.get_clock().now().to_msg.return_value = NS(sec=1, nanosec=0)
        t.rpc = Mock()
        t.rpc.start.return_value = NS(accepted=True, run_id="owned", detail="")
        t.rpc.read.side_effect = [
            NS(known=False, state="FAILED", detail="no previous goal"),
            NS(known=True, state="SUCCEEDED", detail="arrived"),
        ]
        t.rpc.cancel.return_value = NS(accepted=True, detail="ok")
        # Normal cases use completed unary gRPC futures.
        from concurrent.futures import Future

        def reply(op, *a, **kw):
            f = Future()
            f.set_result(op(*a, **kw))
            return f

        for op in (t.rpc.read, t.rpc.start):
            op.future.side_effect = lambda *a, _op=op, **kw: reply(_op, *a, **kw)
        return t

    def test_success_holds_same_arm_for_next_stage(self):
        t = self.trial()
        t.go(1, ExitStack())
        self.assertTrue(t.armed)
        self.assertEqual(t.run_id, "")
        self.assertIsNone(t.planned)
        t.number, t.planned = 2, [2.0, 2.0, 0.3]
        t.rpc.read.side_effect = [
            NS(known=True, state="SUCCEEDED"),
            NS(known=True, state="SUCCEEDED", detail="arrived"),
        ]
        t.go(2, ExitStack())
        self.assertEqual(t.chassis.set_arm.call_count, 1)
        self.assertEqual(t.cleanup(), [])
        self.assertEqual(t.chassis.set_arm.call_args.args[0], False)
        t.rpc.cancel.assert_not_called()

    def test_stop_always_disarms_then_cancels_owned_goal(self):
        for reason in ("SIGTERM", "stdin closed", "operator stop"):
            with self.subTest(reason=reason):
                t = self.trial()

                def accepted(*args, **kwargs):
                    t.interrupt(reason)
                    return NS(accepted=True, run_id="owned", detail="")

                t.rpc.start.side_effect = accepted
                with self.assertRaisesRegex(stage.EndSession, reason):
                    t.go(1, ExitStack())
                manager = Mock()
                manager.attach_mock(t.chassis.set_arm, "arm")
                manager.attach_mock(t.rpc.cancel, "cancel")
                self.assertEqual(t.cleanup(), [])
                self.assertEqual([c[0] for c in manager.mock_calls], ["arm", "cancel"])
                t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_stop_before_late_start_reply(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def wait_for_start(*a, **kw):
            t.interrupt("operator stop")
            return f

        t.rpc.start.future.side_effect = wait_for_start
        with self.assertRaisesRegex(stage.EndSession, "operator stop"):
            t.go(1, ExitStack())
        self.assertFalse(f.cancelled())
        arm = t.chassis.set_arm.side_effect

        def resolve_on_disarm(flag, tick):
            self.assertFalse(flag)
            f.set_result(NS(accepted=True, run_id="later"))
            return arm(flag, tick)

        t.chassis.set_arm.side_effect = resolve_on_disarm
        self.assertEqual(t.cleanup(), [])
        t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="later")

    def test_stop_before_refusal_has_no_goal_to_cancel(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def wait_for_start(*a, **kw):
            t.interrupt("stop")
            return f

        t.rpc.start.future.side_effect = wait_for_start
        with self.assertRaisesRegex(stage.EndSession, "stop"):
            t.go(1, ExitStack())
        f.set_result(NS(accepted=False, run_id=""))
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()

    def test_failed_late_reply_reports_uncertainty_without_canceling_others(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()
        f.set_exception(TimeoutError("timeout"))
        t.own_arm = True
        t.pending_start = f
        errors = t.cleanup()
        self.assertIn("unknown", errors[0])
        t.rpc.cancel.assert_not_called()
        self.assertEqual(t.chassis.set_arm.call_args.args[0], False)

    def test_pending_status_aborted_on_loss_of_control(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def delayed(req, timeout):
            if not t.armed:
                ok = Future()
                ok.set_result(NS(known=False, state="UNKNOWN"))
                return ok
            t.route_health = Mock(side_effect=RuntimeError("map changed"))
            return f

        t.rpc.read.future.side_effect = delayed
        with self.assertRaisesRegex(RuntimeError, "map changed"):
            t.go(1, ExitStack())
        self.assertTrue(f.cancelled())
        self.assertEqual(t.cleanup(), [])
        t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_terminal_failure_exits_disarms(self):
        t = self.trial()
        t.rpc.read.side_effect = [
            NS(known=False, state="FAILED"),
            NS(known=True, state="FAILED", detail="blocked"),
        ]
        with self.assertRaisesRegex(RuntimeError, "FAILED"):
            t.go(1, ExitStack())
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()

    def test_plan_only_or_stale_number_cannot_arm(self):
        t = self.trial()
        t.go(2, ExitStack())
        t.chassis.set_arm.assert_not_called()
        t.chassis = None
        t.go(1, ExitStack())
        t.rpc.start.assert_not_called()

    def test_existing_run_refuses_without_disarming_other_owner(self):
        t = self.trial()
        t.rpc.read.side_effect = [NS(known=True, state="RUNNING", detail="active")]
        with self.assertRaisesRegex(RuntimeError, "Another navigation run"):
            t.go(1, ExitStack())
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()
        t.chassis.set_arm.assert_not_called()

    def test_disarm_failure_still_cancels(self):
        t = self.trial()
        t.own_arm = True
        t.run_id = "owned"
        t.chassis.set_arm.side_effect = RuntimeError("transport failure")
        self.assertTrue(t.cleanup())
        t.rpc.cancel.assert_called_once()

    def test_input_eof_and_stop(self):
        for text, reason in ((b"", "stdin closed"), (b"stop\n", "operator stop")):
            t = self.trial()
            reader, writer = os.pipe()
            self.addCleanup(os.close, reader)
            t.stdin_fd = reader
            os.write(writer, text)
            os.close(writer)
            with self.assertRaisesRegex(stage.EndSession, reason):
                t.tick()

    def test_unknown_or_wrong_status_never_completes(self):
        for result in (
            NS(known=False, state="SUCCEEDED", detail=""),
            NS(known=True, state="SUCCEEDED", run_id="other", detail=""),
        ):
            t = self.trial()
            t.rpc.read.side_effect = [NS(known=False), result]
            with self.assertRaises(RuntimeError):
                t.go(1, ExitStack())
            self.assertEqual(t.cleanup(), [])
            t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_failed_plan_expires_previous_goal(self):
        t = self.trial()
        t.planner = Mock()
        t.planner.server_is_ready.return_value = False
        t.plan([1.0, 2.0, 0.0])
        self.assertIsNone(t.planned)
        t.go(1, ExitStack())
        t.chassis.set_arm.assert_not_called()

    def test_classic_gait_change_or_lost_status_triggers_exit(self):
        c = stage.Chassis.__new__(stage.Chassis)
        c.seen = stage.monotonic()
        c.status = "ARMED: armed; opaque_state_marker=100;"
        with self.assertRaisesRegex(RuntimeError, "gait"):
            c.check("ARMED")
        c.seen -= 3
        c.status = "ARMED: armed; opaque_state_marker=2010;"
        with self.assertRaisesRegex(RuntimeError, "stale"):
            c.check("ARMED")


if __name__ == "__main__":
    unittest.main(verbosity=2)
