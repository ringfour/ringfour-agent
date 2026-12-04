"""Nav2 integration; core retains all execution and verification policy."""
import threading
from typing import Any
from pydantic import BaseModel, ConfigDict
from ..interfaces.navigation import NavigationPlugin
from ..runtime import call_service
from ...server import RpcError


class TfLookupError(Exception):
    """Backend communication error, translated by the navigation handler."""


class Config(BaseModel):
    model_config = ConfigDict(extra='forbid')
    navigate_to_pose: str = '/navigate_to_pose'
    clear_costmaps: list[str] = ['/global_costmap/clear_entirely_global_costmap',
                                '/local_costmap/clear_entirely_local_costmap']


class Nav2Plugin(NavigationPlugin):
    identifier = 'nav2'

    @classmethod
    def validate_config(cls, config):
        return Config.model_validate(config)

    def initialize(self, runtime, config):
        self.runtime, self.config = runtime, config
        self._nav_client = None
        self._costmap_clients = []
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.srv import ClearEntireCostmap
        self.goal_type, self.clear_type = NavigateToPose, ClearEntireCostmap
        self._frames = runtime.frames
        self._lock = threading.RLock()
        self._nav_submission = self._nav_goal_handle = None
        self._nav_result_future = self._nav_feedback = None
        self._nav_stop_epoch = 0
        self._nav_client = ActionClient(runtime.node, NavigateToPose, config.navigate_to_pose)
        for name in config.clear_costmaps:
            self._costmap_clients.append(runtime.node.create_client(ClearEntireCostmap, name))

    def close(self):
        # Called after core has drained tasks and verified their stops.
        try:
            if getattr(self, '_nav_submission', None) is not None:
                self.cancel()
        finally:
            if self._nav_client is not None:
                self._nav_client.destroy()
                self._nav_client = None
            for client in self._costmap_clients:
                self.runtime.node.destroy_client(client)
            self._costmap_clients = []

    def recover(self):
        self.cancel()
        endpoint = self.config.navigate_to_pose
        self.runtime.cancel_all_goals(endpoint)
        return (endpoint,)

    @staticmethod
    def reason(error_code):
        if 200 <= error_code < 300:
            return 'no_path'
        if 100 <= error_code < 200:
            return 'stuck'
        return 'aborted'

    def ready(self, timeout: float = 2.0) -> bool:
        """True when the NavigateToPose action server is up."""
        if self._nav_client is None:
            return False
        return self._nav_client.wait_for_server(timeout_sec=timeout)

    def start(self, pose: dict[str, Any], timeout: float = 5.0) -> None:
        """Send one NavigateToPose goal; blocks until accepted.

        Raises TfLookupError if the server is missing or rejects the
        goal. One active goal at a time (motion is single-writer).
        Call via asyncio.to_thread.
        """
        if self._nav_client is None:
            raise TfLookupError(
                "profile declares no nav2_navigate_to_pose action")
        if not self._nav_client.wait_for_server(timeout_sec=timeout):
            raise TfLookupError(
                "NavigateToPose action server not available "
                "(is the nav stack running?)")
        goal = self.goal_type.Goal()
        goal.pose = self.runtime.pose_stamped(pose)
        with self._lock:
            self._nav_feedback = None
            self._nav_result_future = None
            self._nav_goal_handle = None

        # Captured BEFORE the send. Sending is a round-trip to
        # bt_navigator, and for its whole duration `_nav_goal_handle` is
        # None — so a nav_cancel arriving in that window would find nothing
        # to cancel and return silently while Nav2 went on to accept the
        # goal and drive away. The asyncio task cancel does not save us
        # either: this runs inside asyncio.to_thread, which cannot be
        # interrupted. So we notice after the fact instead.
        with self._lock:
            epoch = self._nav_stop_epoch

        from ...action_submission import ActionSubmission
        guard = self.runtime.check_motion_dispatch
        if guard is not None: guard()
        send_future = self._nav_client.send_goal_async(goal, feedback_callback=self._on_nav_feedback)
        def on_accept(handle, result):
            with self._lock:
                self._nav_goal_handle = handle
                self._nav_result_future = result
        submission = ActionSubmission(send_future, on_accept)
        with self._lock: self._nav_submission = submission
        submission.wait(timeout)
        with self._lock: superseded = self._nav_stop_epoch != epoch
        if superseded: submission.stop()

    def _on_nav_feedback(self, msg: Any) -> None:
        fb = msg.feedback
        p = fb.current_pose.pose
        with self._lock:
            self._nav_feedback = {
                "distance_remaining": float(fb.distance_remaining),
                "navigation_time": fb.navigation_time.sec
                + fb.navigation_time.nanosec * 1e-9,
                "estimated_time_remaining": fb.estimated_time_remaining.sec
                + fb.estimated_time_remaining.nanosec * 1e-9,
                "recoveries": int(fb.number_of_recoveries),
                "pose": {
                    "x": p.position.x, "y": p.position.y, "z": p.position.z,
                    "q": {"x": p.orientation.x, "y": p.orientation.y,
                          "z": p.orientation.z, "w": p.orientation.w},
                    "frame": fb.current_pose.header.frame_id
                    or self._frames.map,
                },
            }

    def feedback(self) -> dict[str, Any] | None:
        with self._lock:
            return self._nav_feedback

    def wait(self, poll: float = 0.1) -> dict[str, Any] | None:
        """One bounded wait step for the active goal's result.

        Returns None while still running (call again), else
        {status: succeeded|canceled|aborted, error_code, error_msg}.
        Call via asyncio.to_thread in a loop so task cancellation can
        interleave.
        """
        with self._lock:
            future = self._nav_result_future
        if future is None:
            raise TfLookupError("no active navigation goal")
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if future.done():
            done.set()
        if not done.wait(poll):
            return None
        from action_msgs.msg import GoalStatus
        wrapped = future.result()
        status = {
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
            GoalStatus.STATUS_CANCELED: "canceled",
            GoalStatus.STATUS_ABORTED: "aborted",
        }.get(wrapped.status, "aborted")
        result = wrapped.result
        with self._lock:
            self._nav_goal_handle = None
            self._nav_result_future = None
        return {
            "status": status,
            "error_code": int(getattr(result, "error_code", 0)),
            "reason": self.reason(int(getattr(result, "error_code", 0))),
            "error_msg": str(getattr(result, "error_msg", "")),
        }

    def cancel(self, timeout: float = 2.0) -> None:
        """Cancel the active/pending goal and require terminal acknowledgement.

        Also valid *before* there is a goal to cancel: the epoch bump makes
        an in-flight send cancel itself the moment it is accepted, which is
        the only way to stop a robot whose goal has not been acknowledged
        yet.
        """
        with self._lock:
            self._nav_stop_epoch += 1
            submission = self._nav_submission
        if submission is not None: submission.stop(timeout)

    def prepare(self, timeout: float = 2.0) -> int:
        """Clear global+local costmaps (housekeeping before each goal).
        Returns how many cleared; missing services are skipped quietly —
        the nav stack may simply not be up yet."""
        cleared = 0
        for client in self._costmap_clients:
            if not client.wait_for_service(timeout_sec=timeout):
                continue
            if call_service(client, self.clear_type.Request(),
                                  timeout) is not None:
                cleared += 1
        return cleared
