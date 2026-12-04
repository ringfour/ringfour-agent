"""Manual real ROS smoke test on isolated domain 186; requires both SLAM nodes.

Uses temporary storage and synthetic scans. Never connects to domain 185.
Run with the Agent and SDK installed in a sourced ROS Jazzy environment.
"""
import os
os.environ['ROS_DOMAIN_ID']='186'
import json, math, subprocess, tempfile, threading, time
from pathlib import Path
from types import SimpleNamespace as NS
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.srv import GetParameters
from lifecycle_msgs.srv import ChangeState
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from ringfour_agent.plugins.loader import load_plugin
from ringfour_agent.plugins.runtime import call_service
from ringfour_agent.slam import SlamManager
from ringfour_agent.server import RpcError
from ringfour.enums import SlamMode

root=Path(tempfile.mkdtemp(prefix='ringfour-slam-contract-'))
processes=[]; logs=[]; plugins=[]; results={}
rclpy.init()
node=Node('ringfour_slam_contract_probe')
executor=MultiThreadedExecutor(); executor.add_node(node)
thread=threading.Thread(target=executor.spin,daemon=True); thread.start()
runtime=NS(node=node,map_odom_correction=lambda:None)

def launch(executable,args):
    log=(root/(Path(executable).name+'.log')).open('w'); logs.append(log)
    processes.append(subprocess.Popen([executable,'--ros-args',*args],stdout=log,stderr=subprocess.STDOUT))

def ready(plugin):
    deadline=time.monotonic()+15
    while not plugin.ready():
        if time.monotonic()>deadline: raise RuntimeError('backend did not become ready')
        time.sleep(.1)

try:
    launch('/opt/ros/jazzy/lib/rtabmap_slam/rtabmap',[
        '-r','__ns:=/rf_rtab','-p',f'database_path:={root}/working.db',
        '-p','subscribe_depth:=false','-p','subscribe_rgb:=false','-p','subscribe_scan:=true'])
    client=node.create_client(GetParameters,'/rf_rtab/rtabmap/get_parameters')
    assert client.wait_for_service(timeout_sec=15); node.destroy_client(client)
    plugin=load_plugin('slam','rtabmap',{'namespace':'/rf_rtab/rtabmap'},runtime)
    plugins.append(plugin); ready(plugin)
    slam=SlamManager(NS(),str(root/'maps'),plugin)
    assert slam.stop() is SlamMode.IDLE
    assert slam.start() is SlamMode.MAPPING
    for operation,args in [('save',('map',)),('load',('map',)),('delete',('map',)),
                           ('localize',(None,'map')),('localize',()),('relocalize',()),('start',(True,))]:
        try: getattr(slam,operation)(*args)
        except RpcError as exc: assert exc.error_type=='CapabilityNotSupported'
        else: raise AssertionError(operation+' unexpectedly supported')
    assert not (root/'maps').exists()
    assert slam.state()['active_map'] is None and slam.state()['saved_maps']==[]
    results['rtabmap']='real services: pause/resume confirmed; unsupported operations rejected'
    launch('/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node',[
        '-r','__ns:=/rf_toolbox','-p','scan_topic:=/probe_scan',
        '-p','base_frame:=base_link','-p','odom_frame:=odom','-p','map_frame:=map',
        '-p','map_update_interval:=0.2','-p','minimum_time_interval:=0.0'])
    client=node.create_client(ChangeState,'/rf_toolbox/slam_toolbox/change_state')
    for transition in (1,3):
        request=ChangeState.Request(); request.transition.id=transition
        assert client.wait_for_service(timeout_sec=15)
        assert call_service(client,request,10).success
    node.destroy_client(client)
    toolbox=load_plugin('slam','slam_toolbox',{'namespace':'/rf_toolbox/slam_toolbox'},runtime)
    plugins.append(toolbox); ready(toolbox)
    pub=node.create_publisher(LaserScan,'/probe_scan',10)
    broadcaster=TransformBroadcaster(node)
    def scan():
        stamp=node.get_clock().now().to_msg()
        tf=TransformStamped(); tf.header.stamp=stamp; tf.header.frame_id='odom'; tf.child_frame_id='base_link'
        tf.transform.rotation.w=1.; broadcaster.sendTransform(tf)
        msg=LaserScan(); msg.header.stamp=stamp; msg.header.frame_id='base_link'
        msg.angle_min=-math.pi; msg.angle_max=math.pi; msg.angle_increment=2*math.pi/359
        msg.range_min=.1; msg.range_max=10.; msg.scan_time=.1; msg.ranges=[3.]*360
        pub.publish(msg)
    timer=node.create_timer(.1,scan); time.sleep(4)
    directory=root/'toolbox-map'; directory.mkdir()
    reference=toolbox.save(directory,'room')
    assert (directory/'room.posegraph').stat().st_size>0 and (directory/'room.data').stat().st_size>0
    toolbox.load(reference); toolbox.localize(reference,{'x':0.,'y':0.})
    toolbox.start(True); toolbox.stop(); toolbox.start()
    node.destroy_timer(timer); toolbox.delete(reference)
    assert not (directory/'room.posegraph').exists()
    results['slam_toolbox']='synthetic scans: serialize/load/localize/start/pause/resume/delete completed'
finally:
    for plugin in reversed(plugins): plugin.close()
    for process in reversed(processes):
        process.terminate()
        try: process.wait(timeout=15)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
    executor.shutdown(timeout_sec=5); thread.join(timeout=5)
    node.destroy_node(); rclpy.shutdown()
    for log in logs: log.close()
    results['artifacts']=str(root); print(json.dumps(results,indent=2))
