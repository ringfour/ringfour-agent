"""Mocked RPC/execution regressions across the algorithm boundary."""
import asyncio
from concurrent.futures import Future
from types import SimpleNamespace as NS, ModuleType
import threading
import sys

import pytest
from ringfour import wire
from ringfour.models import Hello, Welcome
from ringfour.version import CLIENT_VERSION, PROTOCOL_VERSION
from ringfour_agent.bootstrap import build_agent
from ringfour_agent.profile import load_profile
from ringfour_agent.server import Session, RpcError
from ringfour_agent.plugins.loader import PluginLoadError
from ringfour_agent.plugins.nav2 import Nav2Plugin
from test_slam_plugins import runtime


class Socket:
    async def send(self, value): pass


def boot(tmp_path, runtime, content):
    p = tmp_path / 'profile.yaml'
    p.write_text('name: test\nmodel: test\nprotocol: 1\nframes: {map: map, odom: odom, base: base}\n' + content)
    ros = NS(plugin_runtime=lambda: runtime, get_state=lambda: {'pose': {}}, publish_zero=lambda: None)
    return build_agent(load_profile(p), unix_path=str(tmp_path/'socket'), ros=ros, audit_dir=tmp_path/'audit')


def test_rtabmap_rpc_errors_and_handshake(tmp_path, runtime):
    server, ctx = boot(tmp_path, runtime, 'slam: {backend: rtabmap}\n')
    async def run():
        session = Session(Socket())
        hello = Hello(protocol=PROTOCOL_VERSION, client_version=CLIENT_VERSION)
        response = await server._dispatch(session, wire.request(1, 'hello', hello.model_dump()))
        welcome = Welcome.model_validate(wire.parse_message(response)['result'])
        assert 'slam' in welcome.capabilities
        assert welcome.features['integration'] == {
            'slam_backend': 'rtabmap',
            'navigation_backend': None,
            'slam_operations': ['start', 'stop'],
            'controllers': {},
        }
        for method, params in [('slam.save', {'name':'x'}), ('slam.load',{'name':'x'}),
                ('slam.delete',{'name':'x'}), ('slam.localize', {'name':'x'}),
                ('slam.localize', {}), ('slam.relocalize',{}),
                ('slam.wait_for_localization',{}), ('slam.start',{'preserve_graph':True})]:
            runtime.node.calls.clear()
            with pytest.raises(RpcError) as error: await server._registry[method](session,params)
            assert error.value.error_type == 'CapabilityNotSupported'
            assert runtime.node.calls == []
        assert ctx.watch_paths['slam.localization_quality']() == 0
        await server.close()
    try: asyncio.run(run())
    finally: ctx.audit.close()
    assert runtime.node.destroyed == runtime.node.clients


@pytest.mark.parametrize(
    'selection,endpoint',
    [
        ('  nav2_navigate_to_pose: /legacy_nav\n', '/legacy_nav'),
        ('  navigation: {backend: nav2}\n', '/navigate_to_pose'),
        ('  navigation: {backend: nav2, config: {navigate_to_pose: /new_nav}}\n', '/new_nav'),
        ('  navigation: {backend: nav2}\n  nav2_navigate_to_pose: /legacy_nav\n', '/legacy_nav'),
    ],
)
def test_navigation_profile_selection(tmp_path, runtime, monkeypatch, selection, endpoint):
    def initialize(plugin, runtime, config):
        plugin.config = config
        plugin.closed = False

    def close(plugin):
        plugin.closed = True

    monkeypatch.setattr(Nav2Plugin, 'initialize', initialize)
    monkeypatch.setattr(Nav2Plugin, 'close', close)
    server, ctx = boot(tmp_path, runtime, 'mobility:\n  locomotion: omni\n' + selection)
    try:
        assert isinstance(ctx.navigation, Nav2Plugin)
        assert ctx.navigation.config.navigate_to_pose == endpoint
    finally:
        try:
            asyncio.run(server.close())
        finally:
            ctx.audit.close()
    assert ctx.navigation.closed


def test_navigation_profile_conflict(tmp_path, runtime):
    with pytest.raises(PluginLoadError, match='conflicts with legacy nav2_navigate_to_pose'):
        boot(
            tmp_path, runtime,
            'mobility:\n'
            '  locomotion: omni\n'
            '  nav2_navigate_to_pose: /legacy_nav\n'
            '  navigation: {backend: nav2, config: {navigate_to_pose: /new_nav}}\n',
        )


def test_missing_navigation_backend_keeps_task_failure(tmp_path):
    p = tmp_path / 'profile.yaml'
    p.write_text(
        'name: test\nmodel: test\nprotocol: 1\nframes: {map: map, odom: odom, base: base}\n'
        'mobility: {locomotion: omni}\n'
    )
    server, ctx = build_agent(
        load_profile(p), unix_path=str(tmp_path/'socket'), audit_dir=tmp_path/'audit',
        ros=NS(publish_zero=lambda: None), allow_unverified_stops=True,
    )

    async def run():
        session = Session(Socket())
        goal = {'frame': 'map', 'x': 0., 'y': 0., 'q': {'w': 1.}}
        try:
            response = await server._registry['mobility.navigate_to'](session, {'goal': goal})
            record = ctx.tasks._tasks[response['task_id']]
            await record.aio_task
            assert record.state == 'failed'
            assert record.update.error.type == 'NavigationFailed'
            assert record.update.error.data['reason'] == 'no_path'
            assert ctx.lock.owner is None
        finally:
            await server.close()

    try:
        asyncio.run(run())
    finally:
        ctx.audit.close()


class Navigation:
    identifier = 'test-navigation'
    def __init__(self):
        self.calls = []
        self.pending = False
        self.fail_cancel = False
        self.prepare_hook = lambda: None
    def prepare(self): self.calls.append('prepare'); self.prepare_hook()
    def start(self, pose): self.calls.append('dispatch')
    def wait(self, poll):
        if self.pending: return None
        return {'status':'succeeded','error_code':0,'error_msg':'','reason':'aborted'}
    def feedback(self): return None
    def cancel(self):
        self.calls.append('cancel')
        if self.fail_cancel: raise RpcError('CleanupFailed','backend failed cancellation')
    def recover(self):
        self.calls.append('recover')
        return ()
    def close(self): self.calls.append('close')


@pytest.mark.parametrize('case', ['success','arrival_failed','stop_failed','cancel_failed',
                                  'guard','lease','disconnect'])
def test_navigation_core_retains_verification_and_cancellation(tmp_path, runtime, monkeypatch, case):
    from ringfour_agent import stopping
    server, ctx = boot(tmp_path,runtime,'mobility: {locomotion: omni}\n')
    nav = ctx.navigation = Navigation()
    checks=[]
    monkeypatch.setattr(stopping,'require_mobility_stop',lambda *a: checks.append('admit'))
    def stop(*args):
        checks.append('stop')
        if case == 'stop_failed': raise RpcError('StopUnverified','stale odometry')
        return {'verified':True}
    def arrival(*args):
        checks.append('arrival')
        if case == 'arrival_failed': raise RpcError('CompletionUnverified','measured pose disagrees')
        return {'verified':True}
    monkeypatch.setattr(stopping,'verify_mobility_stop',stop)
    monkeypatch.setattr(stopping,'verify_navigation_arrival',arrival)
    async def run():
        session=Session(Socket())
        if case in ('cancel_failed','disconnect'): nav.pending=True
        if case=='cancel_failed': nav.fail_cancel=True
        if case=='guard': nav.prepare_hook=lambda: ctx.state.guard_inhibits.update({'g':True})
        if case=='lease': nav.prepare_hook=lambda: ctx.lock.revoked_clients.add(session.client_id)
        response=await server._registry['mobility.navigate_to'](session,{'goal':{'x':1,'y':0,'z':0,'q':{'w':1,'x':0,'y':0,'z':0},'frame':'map'}})
        record=ctx.tasks._tasks[response['task_id']]
        if nav.pending:
            for _ in range(100):
                if 'dispatch' in nav.calls: break
                await asyncio.sleep(.001)
            ctx.tasks.cancel_for_session(session)
        await asyncio.wait_for(record.aio_task,2.)
        await asyncio.sleep(0)
        if case=='success':
            assert record.state=='succeeded'
            assert 'arrival' in checks and 'stop' in checks
            assert record.update.result['arrival_verification']['verified']
        elif case=='disconnect':
            assert record.state=='cancelled' and 'cancel' in nav.calls and 'stop' in checks
        else:
            assert record.state=='failed'
            if case in ('guard','lease'): assert 'dispatch' not in nav.calls
            if case in ('stop_failed','cancel_failed'): assert 'mobility' in ctx.lock.quarantine
        assert ctx.lock.owner is None
        # Explicit recovery must use the selected navigation integration.
        if case=='cancel_failed':
            from ringfour_agent.recovery import recover_mobility
            nav.fail_cancel=False
            ctx.state.estop_engaged=True
            assert recover_mobility(ctx)['recovered']
            assert 'mobility' not in ctx.lock.quarantine
        await server.close()
    try: asyncio.run(run())
    finally: ctx.audit.close()


@pytest.mark.parametrize('case',['reject','late_accept','cancel_during_submit','cancel_failed'])
def test_nav2_action_submission_contract(monkeypatch,case):
    from ringfour_agent.plugins.nav2 import Config
    from concurrent.futures import ThreadPoolExecutor
    send = Future()
    result = Future()
    cancelled = threading.Event()
    class Handle:
        accepted = case != 'reject'
        def get_result_async(self): return result
        def cancel_goal_async(self):
            cancelled.set()
            future=Future()
            future.set_result(NS(goals_canceling=[] if case=='cancel_failed' else [1]))
            if case!='cancel_failed' and not result.done(): result.set_result(NS(status=5,result=NS()))
            return future
    class Client:
        def __init__(self,*args): pass
        def wait_for_server(self,**kw): return True
        def send_goal_async(self,*args,**kw): return send
        def destroy(self): pass
    for module, content in {'rclpy.action': {'ActionClient':Client},
        'nav2_msgs.action': {'NavigateToPose':NS(Goal=NS)},
        'nav2_msgs.srv': {'ClearEntireCostmap':NS(Request=NS)}}.items():
        fake=ModuleType(module)
        fake.__dict__.update(content)
        monkeypatch.setitem(sys.modules,module,fake)
    runtime=NS(node=None,frames=NS(map='map'),pose_stamped=lambda p:p,check_motion_dispatch=lambda:None)
    nav=Nav2Plugin()
    nav.initialize(runtime,Config(clear_costmaps=[]))
    if case=='reject':
        send.set_result(Handle())
        with pytest.raises(RpcError,match='rejected'): nav.start({},timeout=.01)
    elif case=='late_accept':
        with pytest.raises(RpcError) as error: nav.start({},timeout=.01)
        assert error.value.error_type=='CompletionUnverified'
        send.set_result(Handle())
        assert cancelled.wait(1.)
    elif case=='cancel_failed':
        send.set_result(Handle())
        nav.start({},timeout=.1)
        with pytest.raises(RpcError,match='rejected cancellation'): nav.cancel(timeout=.01)
    else:
        with ThreadPoolExecutor() as pool:
            worker=pool.submit(nav.start,{},.5)
            # Cancellation may arrive before the send acknowledgement exists.
            with pytest.raises(RpcError): nav.cancel(timeout=.01)
            send.set_result(Handle())
            worker.result(timeout=1.)
            assert cancelled.wait(1.)
