"""SLAM Toolbox integration, including compatibility with existing pose graphs."""
import math
from pathlib import Path
from pydantic import BaseModel, ConfigDict, Field
from ringfour.enums import SlamMode
from ..interfaces.slam import SlamPlugin
from ..runtime import call_service
from ...server import RpcError


class Config(BaseModel):
    model_config = ConfigDict(extra='forbid')
    namespace: str = '/slam_toolbox'
    timeout: float = Field(default=20., gt=0, allow_inf_nan=False)


class SlamToolboxPlugin(SlamPlugin):
    identifier = 'slam_toolbox'
    operations = frozenset({'start', 'stop', 'preserve_graph', 'save', 'load',
                            'localize', 'relocalize', 'delete', 'quality'})

    @classmethod
    def validate_config(cls, config):
        return Config.model_validate(config)

    def initialize(self, runtime, config):
        self.runtime, self.config = runtime, config
        self.clients = {}
        from slam_toolbox.srv import SerializePoseGraph, DeserializePoseGraph, Pause, Reset
        from geometry_msgs.msg import Pose2D
        self.pose_type = Pose2D
        self.types = dict(serialize=SerializePoseGraph, deserialize=DeserializePoseGraph,
                          pause=Pause, reset=Reset)
        endpoints = dict(serialize='serialize_map', deserialize='deserialize_map',
                         pause='pause_new_measurements', reset='reset')
        for key, endpoint in endpoints.items():
            self.clients[key] = runtime.node.create_client(
                self.types[key], config.namespace.rstrip('/') + '/' + endpoint)
        self.mode = SlamMode.MAPPING
        self._last_correction = None
        self._jump_level = 1.

    def close(self):
        for client in getattr(self, 'clients', {}).values():
            self.runtime.node.destroy_client(client)
        self.clients = {}

    def ready(self):
        return bool(self.clients) and all(c.service_is_ready() for c in self.clients.values())

    def _call(self, key, request):
        return call_service(self.clients[key], request, self.config.timeout)

    def start(self, preserve_graph=False):
        self.preflight_start(preserve_graph)
        if self.mode is SlamMode.IDLE:
            self._call('pause', self.types['pause'].Request())
        elif self.mode is SlamMode.LOCALIZATION and not preserve_graph:
            request = self.types['reset'].Request()
            request.pause_new_measurements = False
            self._call('reset', request)
        self.mode = SlamMode.MAPPING

    def stop(self):
        if self.mode is SlamMode.MAPPING:
            self._call('pause', self.types['pause'].Request())
            self.mode = SlamMode.IDLE

    def save(self, directory, name):
        request = self.types['serialize'].Request()
        request.filename = str(directory / name)
        result = self._call('serialize', request)
        if result.result != 0:
            raise RpcError('RingfourError', f'slam_toolbox serialization failed (result {result.result})')
        return {'stem': request.filename}

    def _deserialize(self, reference, match_type, pose=None):
        stem = reference['stem']
        if not Path(stem + '.posegraph').is_file():
            raise RpcError('RingfourError', f'no saved SLAM Toolbox pose graph at {stem!r}')
        request = self.types['deserialize'].Request()
        request.filename, request.match_type = stem, match_type
        pose = pose or {}
        q = pose.get('q') or {}
        x, y, z, w = (float(q.get(k, default)) for k, default in [('x',0),('y',0),('z',0),('w',1)])
        theta = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        request.initial_pose = self.pose_type(x=float(pose.get('x', 0)), y=float(pose.get('y', 0)), theta=theta)
        self._call('deserialize', request)

    def load(self, reference):
        self._deserialize(reference, 1)
        self.mode = SlamMode.MAPPING

    def localize(self, reference, pose):
        self._deserialize(reference, 3, pose)
        self.mode = SlamMode.LOCALIZATION

    def delete(self, reference):
        for suffix in ('.posegraph', '.data'):
            Path(reference['stem'] + suffix).unlink(missing_ok=True)

    def legacy_maps(self, root):
        return {p.parent.name: {'stem': str(p.with_suffix(''))}
                for p in root.glob('*/*.posegraph') if p.stem == p.parent.name}

    def sample_quality(self):
        # Preserve the existing Toolbox heuristic; this is not a probability.
        correction = self.runtime.map_odom_correction()
        if correction is None:
            self._last_correction = None
            return 0.
        if self._last_correction is not None:
            dx, dy = correction[0]-self._last_correction[0], correction[1]-self._last_correction[1]
            self._jump_level = (max(.01, self._jump_level*.3) if math.hypot(dx, dy) > .05
                                else min(1., self._jump_level/.85))
        self._last_correction = correction
        return max(0., min(1., self._jump_level))
