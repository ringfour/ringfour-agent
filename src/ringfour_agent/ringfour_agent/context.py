"""AgentContext: the wired-together pieces handlers and the server share.

Built once at startup by bootstrap.build_agent(). Keeping it a plain
dataclass (no behavior) avoids import cycles between server, safety,
tasks and handlers.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any
import uuid

from .audit import AuditLog
from .events import EventHub
from .profile import Profile
from .safety import AgentState, MotionLock, SafetyLayer
from .sensing import FrameCache
from .streams import StreamManager
from .tasks import TaskManager
from .watches import WatchRegistry

if TYPE_CHECKING:
    from .control import ControlManager
    from .vendor import VendorActions
    from .groups import GroupRuntime
    from .places import PlaceStore
    from .shm import ShmStore
    from .slam import SlamManager
    from .teleop import TeleopManager


@dataclass
class AgentContext:
    profile: Profile
    audit: AuditLog
    tasks: TaskManager
    safety: SafetyLayer
    state: AgentState
    lock: MotionLock
    watches: WatchRegistry
    events: EventHub
    frames: FrameCache
    streams: StreamManager
    # The RosInterface (ros.py), or a test fake, or None when running the
    # protocol stack without ROS (unit tests). Typed loosely on purpose:
    # importing ros.py here would drag rclpy into every unit test.
    boot_epoch: str = field(default_factory=lambda: uuid.uuid4().hex)
    background_halts: set = field(default_factory=set)
    guards: Any = None
    commands: Any = None
    motion_journal: Any = None
    motion_handoff: Any = None
    motion_recorder: Any = None
    allow_unverified_stops: bool = False
    ros: Any = None
    teleop: "TeleopManager | None" = None
    # The shared-memory payload store (None only in wire-stack unit
    # tests that never touch sensor methods).
    shm: "ShmStore | None" = None
    # SLAM orchestration + named places (Phase 5; None when not declared).
    # without the capability in the profile).
    slam: "SlamManager | None" = None
    slam_plugin: Any = None
    navigation: Any = None
    places: "PlaceStore | None" = None
    # Watchable path table built from the profile (state_paths.py).
    watch_paths: dict = None  # type: ignore[assignment]
    # Declared groups resolved against the live robot (groups.py):
    # joint names and order come from the controllers, not the profile.
    # Empty when the profile declares no groups.
    groups: "dict[str, GroupRuntime]" = field(default_factory=dict)
    # Control sessions (control.py). None when the profile declares
    # no groups, or when running without ROS.
    control: "ControlManager | None" = None
    # Vendor actions declared in the profile (vendor.py). None when
    # the profile declares none, or when running without ROS.
    actions: "VendorActions | None" = None
