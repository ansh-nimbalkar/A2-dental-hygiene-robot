#!/usr/bin/env python3
"""Exercise real serial code against a private PTY, never physical hardware."""
import importlib.util
import os
from pathlib import Path
import select
import subprocess
import tempfile
import threading
import time
from unittest.mock import patch

os.environ.update(ROS_DOMAIN_ID='95',ROS_LOCALHOST_ONLY='1')
os.environ.setdefault('ROS_LOG_DIR','/tmp/dental-serial-regression-ros')
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from ament_index_python.packages import get_package_prefix
from dental_interfaces.action import ChangeTool
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from action_msgs.msg import GoalStatus

ROOT=Path(__file__).resolve().parents[2]


def main():
    master,slave=os.openpty();port=os.ttyname(slave)
    assert port.startswith('/dev/pts/'),'Only a private pseudo-terminal is permitted'
    spec=importlib.util.spec_from_file_location('workflow',ROOT/'src/dental_bringup/launch/workflow.launch.py')
    workflow=importlib.util.module_from_spec(spec);spec.loader.exec_module(workflow)
    assert workflow.tool_serial_port('auto',fake=True)=='/dev/ttyACM0'
    assert workflow.tool_serial_port(port)==port
    for ports in [[],[Path('/dev/serial/by-id/usb-Teensy-A'),Path('/dev/serial/by-id/usb-Teensy-B')]]:
        with patch.object(workflow.Path,'glob',return_value=ports):
            try:workflow.tool_serial_port('auto')
            except RuntimeError:pass
            else:raise AssertionError('Ambiguous/missing Teensy must be reported before launching')
    with patch.object(workflow.os,'access',return_value=False):
        try:workflow.tool_serial_port(port)
        except RuntimeError:pass
        else:raise AssertionError('Serial permissions must be checked')
    from launch import LaunchContext
    context=LaunchContext();context.launch_configurations.update(tool_serial_port=port,rack_localization='yolo',rack_model='/missing/dental-rack.onnx')
    try:workflow.tool_nodes(context,True,False,'unused','unused',{})
    except RuntimeError as error:assert 'rack_model' in str(error)
    else:raise AssertionError('Missing ONNX must fail before starting hardware')
    context.launch_configurations.update(rack_localization='colour',pickup_before_cleaning='true')
    nodes=workflow.tool_nodes(context,True,False,'unused','unused',{'objects':{'tabletop':{'position_m':[0,0,-.03],'dimensions_m':[1.6,1.4,.06]}}})
    assert len(nodes)==3,'Colour launch must not require an ONNX model'
    rclpy.init();node=rclpy.create_node('dental_serial_regression');states=[]
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    assert node.get_node_names()==[node.get_name()],'Domain 95 must be empty'
    subscription=node.create_subscription(String,'/dental/tools/current',lambda m:states.append(m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    stop=threading.Event()
    def spin():
        while not stop.is_set():rclpy.spin_once(node,timeout_sec=.03)
    thread=threading.Thread(target=spin);thread.start()
    log=Path(tempfile.mkdtemp(prefix='dental-serial-'))/'node.log'
    executable=Path(get_package_prefix('dental_tool_control'))/'lib/dental_tool_control/tool_control_node'
    stream=log.open('w')
    def launch(initial):
        return subprocess.Popen([str(executable),'--ros-args','-p','robot_mode:=real','-p','serial_port:='+port,
            '-p','open_serial_on_goal:=true','-p','use_motion:=false','-p','initial_tool:='+initial,
            '-p','use_rack_gripper:=true','-p','defer_rack_hold:=true','-p','ack_timeout_sec:=1.0'],stdout=stream,stderr=subprocess.STDOUT)
    process=launch('none')
    def wait(future,timeout=10):
        deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:time.sleep(.01)
        assert future.done(),'ROS dependency timeout; see '+str(log)
        return future.result()
    def expect(command,reply=None,ack=True):
        data=b'';deadline=time.monotonic()+8
        while b'\n' not in data and time.monotonic()<deadline:
            if select.select([master],[],[],.1)[0]:data+=os.read(master,100)
        assert data==command,(data,command)
        if ack:os.write(master,reply if reply is not None else command.replace(b'S ',b'OK ',1))
    try:
        action=ActionClient(node,ChangeTool,'/dental/tools/change_tool');assert action.wait_for_server(timeout_sec=10)
        key=node.create_client(SetBool,'/dental/tools/lock');rack=node.create_client(SetBool,'/dental/tools/rack_clamp')
        assume=node.create_client(SetBool,'/dental/tools/assume_attached');ready=node.create_client(Trigger,'/dental/tools/serial_ready')
        assert key.wait_for_service(timeout_sec=5) and rack.wait_for_service(timeout_sec=5)
        assert assume.wait_for_service(timeout_sec=5) and ready.wait_for_service(timeout_sec=5)
        assert not wait(ready.call_async(Trigger.Request())).success
        for attached in [True,False]:
            assert wait(assume.call_async(SetBool.Request(data=attached))).success
            assert not select.select([master],[],[],.1)[0],'Manual state confirmation must not open USB or move servos'
        assert not wait(rack.call_async(SetBool.Request(data=True))).success,'Rack must not cold-open/reset USB'
        future=key.call_async(SetBool.Request(data=False));expect(b'S 0 0\n');assert wait(future).success
        assert wait(ready.call_async(Trigger.Request())).success
        future=rack.call_async(SetBool.Request(data=True));expect(b'S 1 102\n');assert wait(future).success
        for target,commands in [('brush',[b'S 0 0\n',b'S 1 102\n',b'S 0 55\n',b'S 1 0\n']),
                                ('none',[b'S 1 0\n',b'S 1 102\n',b'S 0 0\n']),
                                ('brush',[b'S 0 0\n',b'S 1 102\n',b'S 0 55\n',b'S 1 0\n'])]:
            handle=wait(action.send_goal_async(ChangeTool.Goal(tool_id=target)));assert handle.accepted
            for command in commands:expect(command)
            assert wait(handle.get_result_async()).result.success
            assert not select.select([master],[],[],.2)[0],'Unexpected servo command, including HOLD'
        handle=wait(action.send_goal_async(ChangeTool.Goal(tool_id='none')));assert handle.accepted
        expect(b'S 1 0\n',b'OK 0 0\n')  # Wrong channel must never authorise the next step.
        assert not wait(handle.get_result_async()).result.success
        assert not wait(action.send_goal_async(ChangeTool.Goal(tool_id='brush'))).accepted
        assert not select.select([master],[],[],.2)[0]
        assert 'none' in states and 'brush' in states and 'unknown' in states,states
        assert wait(assume.call_async(SetBool.Request(data=True))).success
        assert not select.select([master],[],[],.1)[0],'Recovery state adoption must not move a servo'
        handle=wait(action.send_goal_async(ChangeTool.Goal(tool_id='none')));assert handle.accepted
        for command in [b'S 1 0\n',b'S 1 102\n',b'S 0 0\n']:expect(command)
        assert wait(handle.get_result_async()).result.success
        handle=wait(action.send_goal_async(ChangeTool.Goal(tool_id='brush')));assert handle.accepted
        expect(b'S 0 0\n',ack=False)
        cancelled=wait(handle.cancel_goal_async());assert len(cancelled.goals_canceling)==1
        assert not select.select([master],[],[],.1)[0],'Cancel must not dispatch the next servo step'
        os.write(master,b'OK 0 0\n')
        result=wait(handle.get_result_async());assert result.status==GoalStatus.STATUS_CANCELED and not result.result.success
        assert not select.select([master],[],[],.2)[0],'Cancelled pick dispatched another servo'
        assert wait(assume.call_async(SetBool.Request(data=False))).success
        # Reproduce restarting the workflow while the brush is already attached.
        # The physical tool must be supported during USB/key initialisation.
        process.terminate();process.wait(timeout=8)
        deadline=time.monotonic()+8
        while (key.service_is_ready() or rack.service_is_ready()) and time.monotonic()<deadline:time.sleep(.03)
        assert not key.service_is_ready() and not rack.service_is_ready(),'Previous serial services did not leave discovery'
        states.clear();process=launch('brush')
        deadline=time.monotonic()+10
        while 'brush' not in states and time.monotonic()<deadline:time.sleep(.03)
        assert 'brush' in states,'Attached-start controller did not start'
        assert key.wait_for_service(timeout_sec=5) and rack.wait_for_service(timeout_sec=5)
        assert action.wait_for_server(timeout_sec=5)
        blocked=wait(rack.call_async(SetBool.Request(data=False)))
        assert not blocked.success and '/dental/tools/lock' in blocked.message,blocked
        assert not select.select([master],[],[],.2)[0],'Cold rack command must not initialise USB or send servo commands'
        future=key.call_async(SetBool.Request(data=True));expect(b'S 0 55\n');assert wait(future).success
        future=rack.call_async(SetBool.Request(data=False));expect(b'S 1 0\n');assert wait(future).success
        handle=wait(action.send_goal_async(ChangeTool.Goal(tool_id='none')));assert handle.accepted
        for command in [b'S 1 0\n',b'S 1 102\n',b'S 0 0\n']:expect(command)
        assert wait(handle.get_result_async()).result.success
        print('PASS: Teensy/model preflight, serial readiness, metadata-only manual/recovery states, both servo channels, repeat pickup/return, no HOLD, wrong ACK rejection, cancellation after in-flight ACK with no next step, and attached-start USB initialisation. Private PTY only.')
    finally:
        process.terminate();process.wait(timeout=8);stream.close()
        stop.set();thread.join();node.destroy_node();rclpy.shutdown();os.close(master);os.close(slave)


if __name__=='__main__':main()
