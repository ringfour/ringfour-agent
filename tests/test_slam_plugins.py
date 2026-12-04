"""Mocked contract tests; live ROS checks are documented separately."""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS, ModuleType
import asyncio
import sys

import pytest
import yaml
from ringfour.enums import SlamMode
from ringfour_agent.plugins.loader import load_plugin, discover, PluginLoadError
from ringfour_agent.plugins.rtabmap import RtabmapPlugin
from ringfour_agent.plugins.slam_toolbox import SlamToolboxPlugin
from ringfour_agent.slam import SlamManager
from ringfour_agent.places import PlaceStore
from ringfour_agent.server import RpcError


def service_type():
    return type('Service', (), {'Request': NS})


class Node:
    def __init__(self):
        self.calls = []
        self.clients = []
        self.destroyed = []
        self.mapping = True
        self.paused = False
        self.serialize_result = 0
        self.confirm_transition = True

    def create_client(self, kind, name):
        node = self
        class Client:
            srv_name = name
            def service_is_ready(self): return True
            def wait_for_service(self, **kw): return True
            def call_async(self, request):
                node.calls.append((name, request))
                response = NS()
                if name.endswith('/get_parameters'):
                    response.values = [NS(type=4, string_value=str(node.mapping).lower()), NS(type=1, bool_value=node.paused)]
                elif name.endswith('/pause') and node.confirm_transition:
                    node.paused = True
                elif name.endswith('/resume') and node.confirm_transition:
                    node.paused = False
                elif name.endswith('/serialize_map'):
                    response.result = node.serialize_result
                    if not response.result:
                        Path(request.filename + '.posegraph').write_text('native')
                        Path(request.filename + '.data').write_text('native data')
                future = Future()
                future.set_result(response)
                return future
        client = Client()
        self.clients.append(client)
        return client

    def destroy_client(self, client): self.destroyed.append(client)


@pytest.fixture
def runtime(monkeypatch):
    for module, types in {'std_srvs.srv': ['Empty'], 'rcl_interfaces.srv': ['GetParameters'],
                          'slam_toolbox.srv': ['SerializePoseGraph','DeserializePoseGraph','Pause','Reset']}.items():
        fake = ModuleType(module)
        for name in types: setattr(fake, name, service_type())
        monkeypatch.setitem(sys.modules, module, fake)
    geometry = ModuleType('geometry_msgs.msg')
    geometry.Pose2D = NS
    monkeypatch.setitem(sys.modules, 'geometry_msgs.msg', geometry)
    return NS(node=Node(), map_odom_correction=lambda: (0.,0.,0.))


def manager(tmp_path, runtime, backend='rtabmap'):
    plugin = load_plugin('slam', backend, {}, runtime)
    ros = NS(get_state=lambda: {'pose': {'x': 1., 'y': 2.}},
             map_grid=lambda **kw: (_ for _ in ()).throw(RuntimeError('no grid')))
    return SlamManager(ros, str(tmp_path / 'maps'), plugin)


@pytest.mark.parametrize('operation,args', [('save',('kitchen',)), ('load',('kitchen',)),
    ('delete',('kitchen',)), ('localize',()), ('localize',(None,'kitchen')), ('relocalize',()),
    ('start',(True,))])
def test_rtabmap_unsupported_before_any_effect(tmp_path, runtime, operation, args):
    slam = manager(tmp_path, runtime)
    runtime.node.calls.clear()
    initial = slam.state()
    with pytest.raises(RpcError) as error:
        getattr(slam, operation)(*args)
    assert error.value.error_type == 'CapabilityNotSupported'
    assert runtime.node.calls == []
    assert not slam.map_dir.exists()
    assert slam.state() == initial
    assert initial['active_map'] is None
    assert initial['saved_maps'] == []
    assert not initial['supports_preserve_graph']


def test_rtabmap_pause_resume_and_state_confirmation(tmp_path, runtime):
    slam = manager(tmp_path, runtime)
    assert slam.stop() is SlamMode.IDLE
    assert slam.start() is SlamMode.MAPPING
    runtime.node.confirm_transition = False
    with pytest.raises(RpcError) as error: slam.stop()
    assert error.value.error_type == 'CompletionUnverified'


def test_rtabmap_does_not_reset_localization_database(tmp_path, runtime):
    slam = manager(tmp_path, runtime)
    runtime.node.mapping = False
    runtime.node.calls.clear()
    with pytest.raises(RpcError) as error: slam.start()
    assert error.value.error_type == 'CapabilityNotSupported'
    assert all(name.endswith('/get_parameters') for name, _ in runtime.node.calls)
    assert not slam.map_dir.exists()


def test_toolbox_named_maps_places_and_legacy_compatibility(tmp_path, runtime):
    slam = manager(tmp_path, runtime, 'slam_toolbox')
    places = PlaceStore(slam)
    places.save('dock', {'x': 1})
    info = slam.save('kitchen')
    assert info['backend'] == 'slam_toolbox'
    assert places.get('dock') == {'x': 1}
    slam.save('bedroom')
    assert slam.saved_maps() == ['bedroom', 'kitchen']
    # Existing maps without plugin manifests retain their native data and places.
    (slam.map_dir / 'kitchen' / 'native.yaml').unlink()
    slam.load('kitchen')
    assert slam.mode is SlamMode.MAPPING
    assert runtime.node.calls[-1][1].match_type == 1
    slam.localize({'x': 2, 'y': 3}, 'kitchen')
    assert runtime.node.calls[-1][1].match_type == 3
    assert slam.mode is SlamMode.LOCALIZATION
    slam.start(True)
    assert places.get('dock') == {'x': 1}
    slam.load('bedroom')
    slam.delete('kitchen')
    assert slam.saved_maps() == ['bedroom']
    with pytest.raises(RpcError): slam.delete('bedroom')


def test_toolbox_rejects_foreign_map_before_ros_call(tmp_path, runtime):
    slam = manager(tmp_path, runtime, 'slam_toolbox')
    directory = slam.map_dir / 'foreign'
    directory.mkdir(parents=True)
    (directory / 'map_info.yaml').write_text(yaml.safe_dump({'backend':'third-party'}))
    for operation in (slam.save, slam.load, slam.delete):
        with pytest.raises(RpcError): operation('foreign')
    assert runtime.node.calls == []


def test_toolbox_serialization_error_does_not_register_map(tmp_path, runtime):
    slam = manager(tmp_path, runtime, 'slam_toolbox')
    runtime.node.serialize_result = 1
    with pytest.raises(RpcError): slam.save('bad')
    assert slam.saved_maps() == []
    assert slam.state()['active_map'] is None


def test_quality_toolbox_missing_tf_and_rtabmap_unsupported(tmp_path, runtime):
    slam = manager(tmp_path, runtime, 'slam_toolbox')
    slam.sample_quality()
    assert slam.quality == 1
    runtime.map_odom_correction = lambda: None
    slam.sample_quality()
    assert slam.quality == 0 and slam.is_lost
    partial = manager(tmp_path, runtime)
    with pytest.raises(RpcError) as error: partial.plugin.require('quality')
    assert error.value.error_type == 'CapabilityNotSupported'


def test_shutdown_releases_all_clients(tmp_path, runtime):
    slam = manager(tmp_path, runtime)
    slam.plugin.close()
    assert runtime.node.destroyed == runtime.node.clients


def test_external_discovery_and_failure_cleanup(monkeypatch, runtime):
    from ringfour_agent.plugins import loader
    class External(RtabmapPlugin):
        identifier = 'external'
    entry = NS(name='external', value='test:External', load=lambda: External)
    monkeypatch.setattr(loader.metadata, 'entry_points', lambda **kw: [entry])
    assert load_plugin('slam','external',{},runtime).identifier == 'external'
    class Broken(External):
        def initialize(self, runtime, config):
            super().initialize(runtime,config)
            raise RuntimeError('initialization exploded')
    entry.load = lambda: Broken
    previous = len(runtime.node.clients)
    with pytest.raises(PluginLoadError, match='initialization exploded'):
        load_plugin('slam','external',{},runtime)
    assert runtime.node.destroyed == runtime.node.clients[previous:]
    Broken.interface_version = 999
    with pytest.raises(PluginLoadError, match='interface version'):
        load_plugin('slam','external',{},runtime)


@pytest.mark.parametrize('backend,config,match', [('missing',{},'not installed'),
    ('rtabmap',{'database_path':'/maps'},'Extra inputs'), ('rtabmap',{'timeout':-1},'greater than')])
def test_invalid_selection_config(backend, config, match, runtime):
    with pytest.raises(PluginLoadError, match=match): load_plugin('slam',backend,config,runtime)
    assert not runtime.node.clients


def test_missing_dependencies_are_actionable(monkeypatch, runtime):
    monkeypatch.setitem(sys.modules,'slam_toolbox.srv',None)
    with pytest.raises(PluginLoadError, match='Install the selected backend ROS interface packages'):
        load_plugin('slam','slam_toolbox',{},runtime)
    assert not runtime.node.clients


def test_discovery_does_not_import_implementations():
    import subprocess
    script = '''
import sys
from ringfour_agent.plugins.loader import discover
assert set(discover('slam')) >= {'slam_toolbox','rtabmap'}
assert set(discover('navigation')) >= {'nav2'}
assert not any(k in sys.modules for k in ['ringfour_agent.plugins.rtabmap','ringfour_agent.plugins.slam_toolbox','ringfour_agent.plugins.nav2','slam_toolbox','nav2_msgs','rclpy'])
'''
    subprocess.run([sys.executable,'-c',script],check=True)
