#!/usr/bin/env python3
"""ROS visualization and virtual motion RPC. This process contains no hardware motion driver."""
import argparse
import json
import math
from pathlib import Path
import socketserver
import struct
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
from kinematics import Arm, matrix_pose, pose_matrix, validate_transform, rotation, sorted_limits

HERE=Path(__file__).resolve().parent
URDF=HERE/'model/urdf/dual_m1013_grippers.urdf'


class Bridge:
    def __init__(self, config):
        self.config=config
        self.arms=[Arm(URDF,a['prefix'],a) for a in config['arms']]
        placements=config.get('base_placements',{})
        self.world_from_controller=[]
        for arm,arm_config in zip(self.arms,config['arms']):
            placement=placements.get(arm_config['prefix'])
            if placement is None:
                raise ValueError('Missing base placement for '+arm_config['prefix'])
            world_from_cad=validate_transform(placement['world_from_base'])
            # arm.base is CAD-base <- controller-base.
            self.world_from_controller.append(world_from_cad @ arm.base)
        self.q=[np.deg2rad(a['initial_deg']) for a in config['arms']]
        self.live=[None,None]; self.live_time=[0.,0.]
        self.lock=threading.RLock(); self.motion_lock=threading.Lock()
        self.cancel=[threading.Event(),threading.Event()]
        self.moving=[False,False];self.real=False
        self.grippers={g['model_prefix']:float(g.get('closed_position_m',0.)) for g in config['grippers']}
        self.gripper_targets=self.grippers.copy()
        self.gripper_updated=time.monotonic()
        for g in config['grippers']:
            opened=float(g.get('open_position_m',g['stroke_m']))
            closed=float(g.get('closed_position_m',0.))
            duration=float(g.get('animation_duration_s',.6))
            if not all(math.isfinite(v) for v in (opened,closed,duration)) or duration<=0 or not 0<=opened<=g['stroke_m'] or not 0<=closed<=g['stroke_m']:
                raise ValueError('Invalid gripper travel/animation configuration')
        self.status='VIRTUAL: RViz only; no hardware commands'

    def request(self, data):
        try:
            op=data['op']
            if op=='ping':
                with self.lock:
                    self.update_grippers()
                    return dict(ok=True,real=self.real,message=self.status,grippers=self.grippers.copy(),gripper_targets=self.gripper_targets.copy())
            if op=='mode':
                with self.lock:
                    if any(self.moving):raise ValueError('Stop virtual motion before switching mode')
                    desired=data['real']
                    if not isinstance(desired,bool):raise ValueError('real must be boolean')
                    if desired and not all(self.config[k] is True for k in ('real_enabled','joint_mapping_verified','gripper_io_mapping_verified')):
                        raise ValueError('实机模式未启用：请先核对关节零位/方向和夹爪IO/极性，再在 config/integration.json 中登记验证结果并重启')
                    self.real=desired;self.live=[None,None];self.live_time=[0.,0.]
                    self.status='REAL: hardware control enabled; waiting for encoder feedback' if desired else 'VIRTUAL: RViz only; no hardware commands'
                    return dict(ok=True,message=self.status)
            if op=='telemetry':
                i=self.index(data)
                q=np.asarray(data['joints_deg'],float)
                if q.shape!=(6,) or not np.isfinite(q).all() or data['serial']!=self.config['arms'][i]['serial']:raise ValueError('Invalid joint telemetry or identity')
                with self.lock:
                    if self.real:self.live[i]=np.deg2rad(q);self.live_time[i]=time.monotonic()
                return dict(ok=True)
            if op=='gripper_level':
                g=next((g for g in self.config['grippers'] if g['io_index']==data['index']),None)
                if g is None or type(data['open']) is not bool:raise ValueError('Invalid gripper action')
                return dict(ok=True,on=g['on_is_open'] if data['open'] else not g['on_is_open'])
            if op=='gripper':
                with self.lock:
                    self.set_gripper(data['index'],data['on'])
                return dict(ok=True,message='夹爪行程动画已启动（按指令估计，无行程传感器反馈）')
            i=self.index(data)
            if op=='stop':
                self.cancel[i].set()
                return dict(ok=True,message='Virtual stop requested')
            if self.real:raise ValueError('Virtual motion disabled in real mode')
            if op=='pose':
                with self.lock:
                    return dict(ok=True,pose=matrix_pose(self.arms[i].fk(self.q[i])),joints_deg=np.rad2deg(self.q[i]).tolist(),moving=self.moving[i])
            if op=='jog_map':
                i=self.index(data)
                axis=int(data['axis']);direction=int(data['direction'])
                if axis not in range(6) or direction not in (-1,1):raise ValueError('Invalid jog mapping request')
                return dict(ok=True,vector=self.common_jog_vector(i,axis,direction).tolist())
            if op in ('move','grasp_relative','jog','joint_jog'):
                if not self.motion_lock.acquire(blocking=False):raise ValueError('Another virtual motion is active')
                try:
                    with self.lock:
                        if self.real:raise ValueError('Mode changed')
                        self.cancel[i].clear();self.moving[i]=True
                    if op in ('move','grasp_relative'):self.move(i,data)
                    elif op=='joint_jog':self.joint_jog(i,data)
                    else:self.jog(i,data)
                    return dict(ok=True,message='RViz 虚拟运动完成；未发送实机指令')
                finally:
                    with self.lock:self.moving[i]=False
                    self.motion_lock.release()
            raise ValueError('Unknown operation')
        except Exception as exc:
            return dict(ok=False,message=str(exc))

    @staticmethod
    def index(data):
        i=data.get('arm')
        if type(i) is not int or i not in (0,1):raise ValueError('Invalid arm index')
        return i

    def set_gripper(self,index,on):
        if type(on) is not bool:raise ValueError('on must be boolean')
        g=next((g for g in self.config['grippers'] if g['io_index']==index),None)
        if g is None:raise ValueError('Unknown gripper')
        with self.lock:
            self.update_grippers()
            self.gripper_targets[g['model_prefix']]=float(g.get('open_position_m',g['stroke_m']) if on==g['on_is_open'] else g.get('closed_position_m',0.))

    def update_grippers(self,now=None):
        """Integrate all commanded finger travel; callers hold self.lock."""
        now=time.monotonic() if now is None else now
        elapsed=max(0.,now-self.gripper_updated)
        self.gripper_updated=now
        for g in self.config['grippers']:
            prefix=g['model_prefix'];current=self.grippers[prefix];target=self.gripper_targets[prefix]
            step=g['stroke_m']/float(g.get('animation_duration_s',.6))*elapsed
            self.grippers[prefix]=current+float(np.clip(target-current,-step,step))

    def wait_gripper(self,index,arm):
        g=next(g for g in self.config['grippers'] if g['io_index']==index)
        while True:
            with self.lock:
                self.update_grippers()
                if self.cancel[arm].is_set():
                    self.gripper_targets[g['model_prefix']]=self.grippers[g['model_prefix']]
                    raise ValueError('Stopped during virtual gripper animation')
                if abs(self.grippers[g['model_prefix']]-self.gripper_targets[g['model_prefix']])<1e-9:return
            time.sleep(.02)

    def common_jog_vector(self,i,axis,direction):
        """Map arm-1 controller axes into the selected arm controller base."""
        common_rotation=self.world_from_controller[0][:3,:3]
        selected_rotation=self.world_from_controller[i][:3,:3]
        local_axis=selected_rotation.T @ common_rotation @ np.eye(3)[axis % 3]
        result=np.zeros(6)
        result[(0 if axis<3 else 3):(3 if axis<3 else 6)]=local_axis*direction
        return result

    def plan_linear(self,i,start,target,speed,acceleration,seed=None):
        # Plan ALL IK waypoints before animation: a failed descent never closes the gripper.
        distance=np.linalg.norm(target[:3,3]-start[:3,3])
        duration=max(distance/(speed/1000),2*math.sqrt(distance/(acceleration/1000)),.25)
        steps=max(2,math.ceil(duration*50))
        if steps>15000:raise ValueError('Virtual segment exceeds five minutes')
        q=(self.q[i] if seed is None else seed).copy();path=[]
        # SO(3) interpolation from rotation vector for a manual pose change.
        from kinematics import rotation_error
        rv=rotation_error(target[:3,:3],start[:3,:3]);angle=np.linalg.norm(rv)
        for k in range(1,steps+1):
            if self.cancel[i].is_set():raise ValueError('Virtual plan cancelled')
            u=k/steps; s=3*u*u-2*u*u*u
            t=start.copy(); t[:3,3]=(1-s)*start[:3,3]+s*target[:3,3]
            if angle>1e-9:t[:3,:3]=rotation(rv/angle,angle*s)@start[:3,:3]
            q=self.arms[i].ik(t,q);path.append(q.copy())
        return path

    def move(self,i,data):
        speed,acc=float(data['speed']),float(data['acceleration'])
        if not all(math.isfinite(v) and v>0 for v in (speed,acc)):raise ValueError('Invalid speed/acceleration')
        start=self.arms[i].fk(self.q[i]);gripper=data.get('gripper',0)
        if 'relative_delta_mm' in data:
            delta=np.asarray(data['relative_delta_mm'],dtype=float)
            if delta.shape!=(3,) or not np.isfinite(delta).all():raise ValueError('Invalid relative grasp displacement')
            target=start.copy()
            # Existing vision calibration returns a delta in robot-2 controller base coordinates.
            target[:3,3]+=delta/1000
        else:
            target=pose_matrix(data['pose'])
            if data.get('lock_orientation',False):target[:3,:3]=start[:3,:3]
        if gripper not in (0,1,2):raise ValueError('Invalid gripper')
        goals=[target]
        if gripper:
            raised=start.copy();raised[2,3]+=.1
            if target[2,3]>=raised[2,3]:raise ValueError('Target above clearance plane')
            above=raised.copy();above[:2,3]=target[:2,3]
            final=above.copy();final[2,3]=target[2,3]
            goals=[raised,above,final]
        seed=self.q[i].copy();paths=[]
        for goal in goals:
            path=self.plan_linear(i,start,goal,speed,acc,seed)
            paths.extend(path);seed=path[-1].copy();start=goal
        if gripper:
            g=next(g for g in self.config['grippers'] if g['io_index']==gripper)
            self.set_gripper(gripper,g['on_is_open'])
            self.wait_gripper(gripper,i)
        deadline=time.monotonic()
        for q in paths:
            if self.cancel[i].is_set():raise ValueError('Virtual motion stopped; plan discarded')
            with self.lock:self.q[i]=q
            deadline+=.02;time.sleep(max(0,deadline-time.monotonic()))
        if gripper:
            if self.cancel[i].wait(1):raise ValueError('Stopped before gripper action')
            # Existing hardware grasp uses ON. Apply the configured polarity here too.
            with self.lock:
                g=next(g for g in self.config['grippers'] if g['io_index']==gripper)
                self.set_gripper(gripper,not g['on_is_open'])
            self.wait_gripper(gripper,i)

    def jog(self,i,data):
        axis,direction,percent=int(data['axis']),int(data['direction']),float(data['percent'])
        if axis not in range(6) or direction not in (-1,1) or not math.isfinite(percent) or not 0<percent<=100:raise ValueError('Invalid jog')
        t=self.arms[i].fk(self.q[i]);step=percent*.00002
        vector=self.common_jog_vector(i,axis,direction)
        if axis<3:t[:3,3]+=vector[:3]*step
        else:t[:3,:3]=rotation(vector[3:],step*5)@t[:3,:3]
        q=self.arms[i].ik(t,self.q[i])
        if not self.cancel[i].is_set():
            with self.lock:self.q[i]=q

    def joint_jog(self,i,data):
        axis,direction,percent=int(data['axis']),int(data['direction']),float(data['percent'])
        if axis not in range(6) or direction not in (-1,1) or not math.isfinite(percent) or not 0<percent<=100:
            raise ValueError('Invalid joint jog')
        q=self.q[i].copy()
        q[axis]+=direction*percent*.0005
        lo,hi=sorted_limits((self.arms[i].lower-self.arms[i].offset)/self.arms[i].sign,
                            (self.arms[i].upper-self.arms[i].offset)/self.arms[i].sign)
        if q[axis]<lo[axis] or q[axis]>hi[axis]:raise ValueError('Joint limit reached')
        if not self.cancel[i].is_set():
            with self.lock:self.q[i]=q

    def joint_snapshot(self):
        names=[];positions=[]
        with self.lock:
            self.update_grippers()
            stale=[]
            for i,a in enumerate(self.config['arms']):
                if self.real:
                    if self.live[i] is None or time.monotonic()-self.live_time[i]>self.config['telemetry_timeout_s']:
                        stale.append(a['serial']);continue
                    q=self.live[i]
                else:q=self.q[i]
                names.extend(f"{a['prefix']}_J{j}" for j in range(1,7));positions.extend(self.arms[i].cad(q).tolist())
            for prefix,value in self.grippers.items():names.append(prefix+'_M1');positions.append(value)
            status=('REAL STALE: '+', '.join(stale)) if stale else self.status
        return names,positions,status


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address=True
    daemon_threads=True


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(310)
        line=self.rfile.readline(65537)
        if len(line)>65536:return
        try:result=self.server.bridge.request(json.loads(line))
        except Exception as e:result=dict(ok=False,message=str(e))
        try:self.wfile.write((json.dumps(result,allow_nan=False)+'\n').encode())
        except OSError:pass


def load_capture(path,stride):
    with path.open('rb') as f:
        header=f.read(16)
        if len(header)!=16:raise ValueError('Short capture header')
        magic,m,b,n=struct.unpack('<4I',header)
        if magic!=0x31434756 or m>65536 or b>150000000 or n>20000000:raise ValueError('Invalid capture header')
        meta=json.loads(f.read(m));image=f.read(b);raw=f.read(n*24)
        if len(raw)!=n*24 or len(image)!=b or not meta['connected']:raise ValueError('Incomplete capture')
        if n!=meta['cloud_width']*meta['cloud_height'] or b!=meta['image_width']*meta['image_height']*3:raise ValueError('Capture dimensions mismatch')
        points=np.frombuffer(raw,dtype='<f8').reshape(-1,3)[::stride].copy()/1000
        valid=np.isfinite(points).all(1)&(points[:,2]>0)
        return meta,image,points[valid].astype('<f4')


def run_ros(bridge,capture_path=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from sensor_msgs.msg import JointState,PointCloud2,PointField,Image
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster,Buffer,TransformListener
    from rclpy.time import Time
    rclpy.init();node=Node('visualgrip_bridge')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    js=node.create_publisher(JointState,'/cad_arm/joint_states',10)
    status=node.create_publisher(String,'/visualgrip/status',qos)
    status_marker=node.create_publisher(Marker,'/visualgrip/status_marker',qos)
    cloud=node.create_publisher(PointCloud2,'/visualgrip/points',qos)
    image_pub=node.create_publisher(Image,'/visualgrip/image',qos)
    cam=bridge.config['camera'];buffer=Buffer();listener=TransformListener(buffer,node)
    valid_links={l.get('name') for l in ET.parse(URDF).getroot().findall('link')}
    broadcaster=StaticTransformBroadcaster(node)
    if cam['verified']:
        if cam['parent'] not in valid_links or not cam.get('source'):raise ValueError('Invalid or undocumented camera parent')
        t=validate_transform(cam['parent_from_camera'])
        # Eigenvector quaternion works for rotations near pi as well.
        from kinematics import rotation_error
        rv=rotation_error(t[:3,:3],np.eye(3));a=np.linalg.norm(rv)
        quat=np.r_[rv/max(a,1e-30)*np.sin(a/2),np.cos(a/2)]
        msg=TransformStamped();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='cad_arm/'+cam['parent'];msg.child_frame_id='camera_optical_frame'
        msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=map(float,t[:3,3])
        msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z,msg.transform.rotation.w=map(float,quat)
        broadcaster.sendTransform(msg)
    last_capture=None;last_status=None
    def tick():
        nonlocal last_capture,last_status
        names,positions,text=bridge.joint_snapshot()
        if not cam['verified']:text+=' | CAMERA UNCALIBRATED: image available; world cloud withheld'
        if not all(p['verified'] for p in bridge.config.get('base_placements',{}).values()):text+=' | BASE PLACEMENT UNVERIFIED'
        msg=JointState();msg.header.stamp=node.get_clock().now().to_msg();msg.name=names;msg.position=positions;js.publish(msg)
        if text!=last_status:
            s=String();s.data=text;status.publish(s);node.get_logger().info(text);last_status=text
            marker=Marker();marker.header.frame_id='cad_arm/world';marker.ns='visualgrip';marker.id=0;marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
            marker.pose.position.z=1.8;marker.pose.orientation.w=1.;marker.scale.z=.06;marker.color.a=1.;marker.color.r=1. if bridge.real else .2;marker.color.g=.3 if bridge.real else 1.;marker.color.b=.3;marker.text=text.replace(' | ','\n');status_marker.publish(marker)
        path=capture_path or HERE/'runtime/capture.bin'
        if not path.exists():return
        signature=(path.stat().st_mtime_ns,path.stat().st_size)
        if signature==last_capture:return
        try:
            meta,bgr,points=load_capture(path,max(1,int(cam['stride'])))
            im=Image();im.header.stamp=msg.header.stamp;im.header.frame_id='camera_optical_frame';im.width=meta['image_width'];im.height=meta['image_height'];im.encoding='bgr8';im.step=im.width*3;im.data=bgr;image_pub.publish(im)
            if cam['verified']:
                # Freeze each captured scene in world, so moving an eye-in-hand camera later
                # cannot drag an old point cloud with it. Camera must be stationary for capture.
                trans=buffer.lookup_transform('cad_arm/world','camera_optical_frame',Time())
                q=trans.transform.rotation;v=np.array([q.x,q.y,q.z]);w=q.w
                k=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
                r=np.eye(3)+2*w*k+2*k@k
                tr=trans.transform.translation
                points=(points@r.T+np.array([tr.x,tr.y,tr.z])).astype('<f4')
                pc=PointCloud2();pc.header.stamp=msg.header.stamp;pc.header.frame_id='cad_arm/world';pc.height=1;pc.width=len(points)
                pc.fields=[PointField(name=n,offset=j*4,datatype=PointField.FLOAT32,count=1) for j,n in enumerate('xyz')];pc.point_step=12;pc.row_step=len(points)*12;pc.is_dense=True;pc.data=points.tobytes();cloud.publish(pc)
            last_capture=signature
        except Exception as exc:
            node.get_logger().warning('Capture/TF pending: '+str(exc))
    node.create_timer(.02,tick)
    from rclpy.executors import ExternalShutdownException
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        import signal
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()


def main():
    p=argparse.ArgumentParser();p.add_argument('--rpc-only',action='store_true');p.add_argument('--config',type=Path,default=HERE/'config/integration.json');p.add_argument('--port',type=int,default=18764);p.add_argument('--capture-path',type=Path);args=p.parse_args()
    if not 1024<=args.port<=65535:raise ValueError('Invalid RPC port')
    bridge=Bridge(json.loads(args.config.read_text()))
    with Server(('127.0.0.1',args.port),Handler) as server:
        server.bridge=bridge
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        try:
            if args.rpc_only:thread.join()
            else:run_ros(bridge,args.capture_path)
        finally:
            for event in bridge.cancel:event.set()
            server.shutdown()
if __name__=='__main__':main()
