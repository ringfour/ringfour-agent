"""SLAM contract v1. All methods are blocking and run off the RPC loop.

Native references are JSON-compatible dictionaries interpreted only by the
plugin. Core owns names, metadata and places. A storage directory supplied
to save is a core-managed location; implementations may use backend-local
storage instead and return an opaque reference to it.
"""
from abc import ABC, abstractmethod
from pathlib import Path
from ringfour.enums import SlamMode


class SlamPlugin(ABC):
    interface_version = 1
    category = 'slam'
    identifier: str
    operations: frozenset[str] = frozenset()
    mode = SlamMode.IDLE

    @classmethod
    @abstractmethod
    def validate_config(cls, config: dict): ...

    @abstractmethod
    def initialize(self, runtime, config): ...

    @abstractmethod
    def close(self): ...

    @abstractmethod
    def ready(self) -> bool: ...

    def require(self, operation):
        if operation not in self.operations:
            from ...server import RpcError
            raise RpcError('CapabilityNotSupported',
                           f'{self.identifier} does not support SLAM {operation}')

    def preflight_start(self, preserve_graph=False):
        """Reject unsupported requests before core bookkeeping or ROS effects."""
        self.require('start')
        if preserve_graph:
            self.require('preserve_graph')

    def start(self, preserve_graph=False):
        self.preflight_start(preserve_graph)
        raise NotImplementedError

    def stop(self):
        self.require('stop')
        raise NotImplementedError

    def save(self, directory: Path, name: str) -> dict:
        self.require('save')
        raise NotImplementedError

    def load(self, reference: dict):
        self.require('load')
        raise NotImplementedError

    def localize(self, reference: dict, pose: dict):
        self.require('localize')
        raise NotImplementedError

    def relocalize(self, reference: dict, pose: dict):
        self.require('relocalize')
        self.localize(reference, pose)

    def delete(self, reference: dict):
        """Delete native data. Core removes metadata/places after success."""
        self.require('delete')
        raise NotImplementedError

    def legacy_maps(self, root: Path) -> dict[str, dict]:
        """Discover native maps saved before plugin manifests existed."""
        return {}

    def sample_quality(self) -> float | None:
        """Return measured/estimated quality in [0,1], or None if unavailable."""
        return None
