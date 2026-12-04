"""RTAB-Map via its stock ROS services. No native persistence is advertised."""
from threading import RLock

from pydantic import BaseModel, ConfigDict, Field
from ringfour.enums import SlamMode
from ..interfaces.slam import SlamPlugin
from ..runtime import call_service
from ...server import RpcError


class Config(BaseModel):
    model_config = ConfigDict(extra='forbid')
    namespace: str = '/rtabmap'
    timeout: float = Field(default=5., gt=0, allow_inf_nan=False)


class RtabmapPlugin(SlamPlugin):
    identifier = 'rtabmap'
    operations = frozenset({'start', 'stop'})

    @classmethod
    def validate_config(cls, config):
        return Config.model_validate(config)

    def initialize(self, runtime, config):
        self.runtime, self.config = runtime, config
        self.clients = {}
        self._mode_lock = RLock()
        from std_srvs.srv import Empty
        from rcl_interfaces.srv import GetParameters
        self.empty_type, self.parameters_type = Empty, GetParameters
        for name, kind in [('pause', Empty), ('resume', Empty), ('get_parameters', GetParameters)]:
            self.clients[name] = runtime.node.create_client(kind, config.namespace.rstrip('/') + '/' + name)
        self._refresh_mode()

    def close(self):
        for client in getattr(self, 'clients', {}).values():
            self.runtime.node.destroy_client(client)
        self.clients = {}

    def ready(self):
        return bool(self.clients) and all(c.service_is_ready() for c in self.clients.values())

    def _refresh_mode(self):
        request = self.parameters_type.Request()
        request.names = ['Mem/IncrementalMemory', 'is_rtabmap_paused']
        values = call_service(self.clients['get_parameters'], request, self.config.timeout).values
        if (len(values) != 2 or values[0].type != 4 or
                values[0].string_value not in ('true', 'false') or values[1].type != 1):
            raise RpcError('CompletionUnverified', 'RTAB-Map mapping/paused state is unavailable')
        self._mapping = values[0].string_value == 'true'
        self._paused = values[1].bool_value
        self.mode = (SlamMode.IDLE if self._paused else
                     SlamMode.MAPPING if self._mapping else SlamMode.LOCALIZATION)

    def preflight_start(self, preserve_graph=False):
        super().preflight_start(preserve_graph)
        # Parameter reads have no backend side effects. Resetting a localization
        # database would violate Ringfour's preservation of saved maps.
        with self._mode_lock:
            self._refresh_mode()
            if not self._mapping:
                raise RpcError('CapabilityNotSupported',
                               'rtabmap cannot start a fresh mapping session from localization while preserving the saved database')

    def start(self, preserve_graph=False):
        with self._mode_lock:
            self.preflight_start(preserve_graph)
            if self._paused:
                call_service(self.clients['resume'], self.empty_type.Request(), self.config.timeout)
                self._refresh_mode()
                if self.mode is not SlamMode.MAPPING:
                    raise RpcError('CompletionUnverified', 'RTAB-Map did not confirm mapping resumed')

    def stop(self):
        with self._mode_lock:
            self._refresh_mode()
            # Existing Ringfour stop only pauses mapping; localization is unchanged.
            if self.mode is SlamMode.MAPPING:
                call_service(self.clients['pause'], self.empty_type.Request(), self.config.timeout)
                self._refresh_mode()
                if self.mode is not SlamMode.IDLE:
                    raise RpcError('CompletionUnverified', 'RTAB-Map did not confirm mapping paused')

    def sample_quality(self):
        with self._mode_lock:
            self._refresh_mode()
        # No validated confidence metric for this integration. Core retains the
        # wire's zero/no-evidence value; localization waits are unsupported.
        return None
