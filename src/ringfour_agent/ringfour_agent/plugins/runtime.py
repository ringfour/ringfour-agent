"""The ROS facilities available to trusted algorithm integrations."""
from dataclasses import dataclass
from typing import Any, Callable
import threading


@dataclass(frozen=True)
class PluginRuntime:
    node: Any
    frames: Any
    map_odom_correction: Callable
    current_pose: Callable
    pose_stamped: Callable
    check_motion_dispatch: Callable
    cancel_all_goals: Callable


def call_service(client, request, timeout=5.):
    from ..server import RpcError
    if not client.wait_for_service(timeout_sec=min(timeout, 5.)):
        raise RpcError('RingfourError', f'ROS service {client.srv_name!r} is unavailable')
    future = client.call_async(request)
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
        raise RpcError('CompletionUnverified', f'ROS service {client.srv_name!r} timed out; its outcome is unknown')
    return future.result()
