"""Bounded software-only DDS/TF/cloud test; never contacts robot or camera IPs."""
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from sensor_msgs.msg import JointState,PointCloud2,Image
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
HERE=Path(__file__).resolve().parents[1]
ROOT=HERE.parent
RPC_PORT=18765
sys.path.insert(0,str(HERE))
from kinematics import origin

def rpc(data):
    with socket.create_connection(('127.0.0.1',RPC_PORT),timeout=2) as s:
        s.settimeout(60)
        s.sendall((json.dumps(data)+'\n').encode());return json.loads(s.makefile('rb').readline())


def main():
    # Reject concurrent integration to avoid touching someone else's bridge or capture.
    try:
        rpc({'op':'ping'})
    except OSError:pass
    else:raise RuntimeError('An integration session is already running')
    config=json.loads((HERE/'config/integration.json').read_text())
    config['camera'].update(verified=True,parent='world',source='SYNTHETIC SOFTWARE TEST ONLY')
    config['camera']['parent_from_camera'][0][3]=.5
    config['camera']['stride']=1
    report={};process=None
    with tempfile.TemporaryDirectory(prefix='visualgrip-smoke-') as directory:
        path=Path(directory)/'test.json';path.write_text(json.dumps(config))
        capture=Path(directory)/'capture.bin'
        log=(HERE/'logs/ros_smoke.log').open('w')
        try:
            process=subprocess.Popen(['bash',str(HERE/'start_ros.sh'),'rviz:=false','config:='+str(path),
                                      'rpc_port:='+str(RPC_PORT),'capture_path:='+str(capture)],
                                      stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init();node=rclpy.create_node('integration_software_check')
            buffer=Buffer();listener=TransformListener(buffer,node)
            joints=[];clouds=[];images=[];statuses=[]
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            subs=[node.create_subscription(JointState,'/cad_arm/joint_states',joints.append,10),node.create_subscription(PointCloud2,'/visualgrip/points',clouds.append,qos),node.create_subscription(Image,'/visualgrip/image',images.append,qos),node.create_subscription(String,'/visualgrip/status',statuses.append,qos)]
            def until(predicate,seconds=15):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    if process.poll() is not None:raise RuntimeError('ROS exited; inspect logs/ros_smoke.log')
                    rclpy.spin_once(node,timeout_sec=.05)
                    if predicate():return
                raise TimeoutError('DDS/TF condition not satisfied')
            until(lambda:joints and buffer.can_transform('cad_arm/world','cad_arm/left_Link8',Time()))
            report['joint_states_and_both_tf_chains']=buffer.can_transform('cad_arm/world','cad_arm/right_Link8',Time())
            rpc({'op':'gripper','index':1,'on':True})
            until(lambda:abs(dict(zip(joints[-1].name,joints[-1].position)).get('right_M1',0)-.005)<1e-8)
            report['mimic_finger_tf']=buffer.can_transform('cad_arm/right_Link6','cad_arm/right_Link8',Time())
            # Verify both active and mimic fingers animate in opposite directions.
            for prefix,index,stroke in [('right',1,.005),('left',2,.011)]:
                rpc({'op':'gripper','index':index,'on':False})
                until(lambda:abs(dict(zip(joints[-1].name,joints[-1].position)).get(prefix+'_M1',-1))<1e-8)
                expected_origin=[-.0007,.031,.33641] if prefix=='right' else [.040056,.027345,-.329]
                def closed_tf_ready():
                    for finger in (7,8):
                        t=buffer.lookup_transform('cad_arm/'+prefix+'_Link6','cad_arm/'+prefix+'_Link'+str(finger),Time()).transform.translation
                        if not np.allclose([t.x,t.y,t.z],expected_origin,atol=1e-9,rtol=0):return False
                    return True
                until(closed_tf_ready)
                closed=[buffer.lookup_transform('cad_arm/'+prefix+'_Link6','cad_arm/'+prefix+'_Link'+str(finger),Time()) for finger in (7,8)]
                start=len(joints)
                rpc({'op':'gripper','index':index,'on':True})
                until(lambda:abs(dict(zip(joints[-1].name,joints[-1].position)).get(prefix+'_M1',0)-stroke)<1e-8)
                root=ET.parse(HERE/'model/urdf/dual_m1013_grippers.urdf').getroot()
                expected_deltas=[]
                for finger in (1,2):
                    j=root.find(f"joint[@name='{prefix}_M{finger}']")
                    expected_deltas.append(origin(j.find('origin'))[:3,:3]@np.fromstring(j.find('axis').get('xyz'),sep=' ')*stroke)
                def opened_tf_ready():
                    for finger,c,d in zip((7,8),closed,expected_deltas):
                        t=buffer.lookup_transform('cad_arm/'+prefix+'_Link6','cad_arm/'+prefix+'_Link'+str(finger),Time()).transform.translation
                        delta=np.array([getattr(t,k)-getattr(c.transform.translation,k) for k in 'xyz'])
                        if not np.allclose(delta,d,atol=1e-8,rtol=0):return False
                    return True
                until(opened_tf_ready)
                opened=[buffer.lookup_transform('cad_arm/'+prefix+'_Link6','cad_arm/'+prefix+'_Link'+str(finger),Time()) for finger in (7,8)]
                deltas=[np.array([getattr(o.transform.translation,k)-getattr(c.transform.translation,k) for k in 'xyz']) for o,c in zip(opened,closed)]
                intermediate=[dict(zip(s.name,s.position)).get(prefix+'_M1',0) for s in joints[start:]]
                report[prefix+'_gripper_animated_mimic']=bool(np.allclose(deltas[0],-deltas[1],atol=1e-6) and abs(np.linalg.norm(deltas[0])-stroke)<1e-6 and any(0<v<stroke for v in intermediate))
            for prefix in ('right','left'):
                pose=buffer.lookup_transform('cad_arm/'+prefix+'_Link1','cad_arm/'+prefix+'_base_link',Time()).transform.translation
                report[prefix+'_base_70mm_below_link1']=bool(np.allclose([pose.x,pose.y,pose.z],[0,0,-.07],atol=1e-7))
            meta=json.dumps(dict(connected=True,cloud_width=2,cloud_height=1,image_width=2,image_height=1)).encode()
            cloud=np.array([[100,200,1000],[200,300,1500]],dtype='<f8').tobytes()
            capture.write_bytes(struct.pack('<4I',0x31434756,len(meta),6,2)+meta+bytes([1,2,3,4,5,6])+cloud)
            until(lambda:clouds and images)
            actual=np.frombuffer(bytes(clouds[-1].data),dtype='<f4').reshape(-1,3)
            report['cloud_transform_and_units']=bool(np.allclose(actual,[[.6,.2,1],[.7,.3,1.5]],atol=1e-6))
            report['cloud_world_frame']=clouds[-1].header.frame_id=='cad_arm/world'
            report['rgb_image']=images[-1].encoding=='bgr8' and images[-1].width==2
            report['default_virtual']=rpc({'op':'ping'})['real'] is False
            start_index=len(joints);motion_result=[]
            motion=threading.Thread(target=lambda:motion_result.append(rpc({
                'op':'grasp_relative','arm':1,'relative_delta_mm':[5,0,-5],
                'speed':250,'acceleration':250,'gripper':1})))
            motion.start()
            until(lambda:not motion.is_alive(),seconds=20);motion.join()
            samples=[]
            for state in joints[start_index:]:
                values=dict(zip(state.name,state.position))
                samples.append(tuple(round(values.get(f'left_J{i}',0),5) for i in range(1,7)))
            report['rviz_virtual_grasp_animation']=bool(motion_result and motion_result[0].get('ok') and len(set(samples))>5)
            wine=str(ROOT/'.tools/visualgrip-wine10/usr/lib/wine/wine64')
            env=dict(os.environ,WINEPREFIX=str(ROOT/'visualgrip/prefix'),WINEARCH='win64',WINEDLLOVERRIDES='mscoree,mshtml,winemenubuilder=',WINEDEBUG='-all',VISUALGRIP_BRIDGE_PORT=str(RPC_PORT))
            result=subprocess.run([wine,str(HERE/'tests/virtual_api_test.exe')],env=env,cwd=HERE/'app',stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=30)
            report['wine_virtual_robot_api']=result.returncode==0 and 'VIRTUAL_API_PASS' in result.stdout
            report['wine_output']=result.stdout[-1500:]
            result=subprocess.run([wine,str(HERE/'tests/ui_controls_test.exe')],env=env,cwd=HERE/'app',stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=30)
            report['both_arm_controls_visible']=result.returncode==0 and 'UI_CONTROLS_PASS' in result.stdout
            report['ui_output']=result.stdout[-1500:]
            if not all(v for k,v in report.items() if k not in ('wine_output','ui_output')):raise AssertionError(report)
            print(json.dumps(report,indent=2))
            (HERE/'logs/software_verification.json').write_text(json.dumps(report,indent=2)+'\n')
            node.destroy_node();rclpy.shutdown()
        finally:
            capture.unlink(missing_ok=True)
            if process and process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL)
            log.close()
if __name__=='__main__':main()
