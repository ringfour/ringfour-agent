"""Navigation contract v1. Backend success is not verified physical arrival.

start must retain uncertain/late acceptance for cancel, including cancellation
requested while submission is pending. All waits and cancellation are bounded.
Core owns admission, tasks, routes, measured stops/arrival and quarantine.
"""
from abc import ABC, abstractmethod


class NavigationPlugin(ABC):
    interface_version = 1
    category = 'navigation'
    identifier: str

    @classmethod
    @abstractmethod
    def validate_config(cls, config): ...

    @abstractmethod
    def initialize(self, runtime, config): ...

    @abstractmethod
    def close(self): ...

    @abstractmethod
    def ready(self, timeout=2.): ...

    @abstractmethod
    def prepare(self): ...

    @abstractmethod
    def start(self, pose, timeout=5.): ...

    @abstractmethod
    def feedback(self): ...

    @abstractmethod
    def wait(self, poll=.1):
        """None while pending; otherwise status, reason, error_code, error_msg."""

    @abstractmethod
    def cancel(self, timeout=2.): ...

    @abstractmethod
    def recover(self) -> tuple[str, ...]:
        """Cancel orphan work and report the ROS action names that were cancelled."""
