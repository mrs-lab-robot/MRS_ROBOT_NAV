import threading
import time
import unittest
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as RosTime

from openflex_nav_service.nav_service import NavigationService


class FakeFuture:
    def __init__(self, result=None):
        self._result = result
        self.callbacks = []

    def result(self):
        return self._result

    def add_done_callback(self, callback):
        self.callbacks.append(callback)


class FakeHandle:
    accepted = True

    def __init__(self):
        self.cancel_calls = 0
        self.result_future = FakeFuture()

    def cancel_goal_async(self):
        self.cancel_calls += 1

    def get_result_async(self):
        return self.result_future


class FakeActionClient:
    def __init__(self):
        self.ready = True
        self.goals = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        return FakeFuture()


class FakeTime:
    @staticmethod
    def to_msg():
        return RosTime()


class FakeClock:
    @staticmethod
    def now():
        return FakeTime()


class FakeLogger:
    def info(self, *_args):
        pass

    def warning(self, *_args):
        pass


def make_service(phase="navigating", handle=None):
    service = object.__new__(NavigationService)
    service.lock = threading.Lock()
    service.map_frame = "map"
    service.action_client = FakeActionClient()
    service.max_nav_secs = 300.0
    service.get_clock = lambda: FakeClock()
    service.get_logger = lambda: FakeLogger()
    service.task = {
        "seq": 1,
        "request_id": "req-1",
        "place": "门口",
        "x": -2.168,
        "y": -1.389,
        "yaw": -1.571,
        "phase": phase,
        "detail": "",
        "goal_handle": handle,
        "cancel_requested": False,
        "pause_requested": False,
        "paused": False,
        "paused_at": None,
        "paused_total": 0.0,
        "remaining_distance": None,
        "recoveries": 0,
        "started": time.monotonic(),
    }
    return service


class TestNavigationPauseResume(unittest.TestCase):
    def test_pause_waits_for_nav2_cancel_then_resume_same_request(self):
        handle = FakeHandle()
        service = make_service(handle=handle)

        code, response = service.pause({"request_id": "req-1"})
        self.assertEqual(code, 200)
        self.assertEqual(response["status"], "pausing")
        self.assertEqual(service.task["phase"], "pausing")
        self.assertTrue(service.task["pause_requested"])
        self.assertEqual(handle.cancel_calls, 1)

        service._on_result(
            service.task,
            FakeFuture(SimpleNamespace(status=GoalStatus.STATUS_CANCELED)),
        )
        self.assertEqual(service.task["phase"], "paused")
        self.assertTrue(service.task["paused"])
        self.assertIsNotNone(service.task["paused_at"])

        code, response = service.resume({"request_id": "req-1"})
        self.assertEqual(code, 200)
        self.assertEqual(response["status"], "resumed")
        self.assertEqual(response["request_id"], "req-1")
        self.assertEqual(service.task["phase"], "accepted")
        self.assertFalse(service.task["paused"])
        self.assertEqual(len(service.action_client.goals), 1)
        self.assertAlmostEqual(
            service.action_client.goals[0].pose.pose.position.x, -2.168, places=3)

    def test_pause_before_goal_accepted_cancels_once_handle_arrives(self):
        service = make_service(phase="accepted", handle=None)
        handle = FakeHandle()

        code, response = service.pause({"request_id": "req-1"})
        self.assertEqual(code, 200)
        self.assertEqual(response["status"], "pausing")

        service._on_goal_response(service.task, FakeFuture(handle))
        self.assertEqual(service.task["phase"], "pausing")
        self.assertEqual(service.task["goal_handle"], handle)
        self.assertEqual(handle.cancel_calls, 1)

        service._on_result(
            service.task,
            FakeFuture(SimpleNamespace(status=GoalStatus.STATUS_CANCELED)),
        )
        self.assertEqual(service.task["phase"], "paused")

    def test_cancel_from_paused_is_immediate(self):
        service = make_service(phase="paused", handle=None)
        service.task["paused"] = True
        service.task["paused_at"] = time.monotonic()

        code, response = service.cancel({"request_id": "req-1"})
        self.assertEqual(code, 200)
        self.assertEqual(response["status"], "cancelled")
        self.assertEqual(service.task["phase"], "cancelled")
        self.assertFalse(service.task["paused"])

    def test_resume_requires_paused_task(self):
        service = make_service(phase="navigating", handle=FakeHandle())
        code, response = service.resume({"request_id": "req-1"})
        self.assertEqual(code, 200)
        self.assertEqual(response["status"], "not_paused")
        self.assertEqual(len(service.action_client.goals), 0)

    def test_success_while_pause_requested_completes_not_paused(self):
        handle = FakeHandle()
        service = make_service(handle=handle)
        service.pause({"request_id": "req-1"})
        service._on_result(
            service.task,
            FakeFuture(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)),
        )
        self.assertEqual(service.task["phase"], "completed")
        self.assertFalse(service.task["paused"])
        self.assertFalse(service.task["pause_requested"])


if __name__ == "__main__":
    unittest.main()
