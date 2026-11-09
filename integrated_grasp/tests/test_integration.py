import copy
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from bridge import Bridge,load_capture,HERE,URDF
from kinematics import matrix_pose,pose_matrix,rotation,origin
from calibrate import fit,residual


class IntegrationTests(unittest.TestCase):
    def setUp(self):self.b=Bridge(json.loads((HERE/'config/integration.json').read_text()))

    def test_startup_and_real_gate(self):
        self.assertFalse(self.b.real)
        self.assertFalse(self.b.request({'op':'mode','real':True})['ok'])
        self.assertFalse(self.b.real)
        self.assertFalse(self.b.request({'op':'move','arm':1,'pose':[float('nan')]*6,'speed':30,'acceleration':30})['ok'])
        self.assertFalse(any(self.b.moving))

    def test_fk_ik_roundtrip(self):
        for arm in self.b.arms:
            q=np.deg2rad([12,-25,70,15,35,-10]);target=arm.fk(q)
            result=arm.ik(target,q+.02)
            actual=arm.fk(result)
            self.assertLess(np.linalg.norm(target[:3,3]-actual[:3,3]),.0003)
            self.assertTrue(np.allclose(pose_matrix(matrix_pose(target)),target,atol=1e-6))
        for degrees in ([30,0,20],[30,180,20],[40,60,-20]):
            t=pose_matrix([1,2,3]+degrees)
            self.assertTrue(np.allclose(pose_matrix(matrix_pose(t)),t,atol=1e-6))

    def test_mimic_and_polarity(self):
        root=ET.parse(URDF).getroot()
        for g in self.b.config['grippers']:
            prefix=g['model_prefix']
            joints=[root.find(f"joint[@name='{prefix}_M{i}']") for i in (1,2)]
            self.assertEqual(joints[1].find('mimic').get('joint'),prefix+'_M1')
            axes=[np.fromstring(j.find('axis').get('xyz'),sep=' ') for j in joints]
            self.assertTrue(np.allclose(axes[0],-axes[1]))
            self.b.set_gripper(g['io_index'],g['on_is_open'])
            self.b.update_grippers(self.b.gripper_updated+1.)
            self.assertEqual(self.b.grippers[prefix],g['stroke_m'])
            self.b.set_gripper(g['io_index'],not g['on_is_open'])
            self.b.update_grippers(self.b.gripper_updated+1.)
            self.assertEqual(self.b.grippers[prefix],0)

    def test_gripper_animation_reduces_actual_mesh_gap_when_open(self):
        root=ET.parse(URDF).getroot()
        for g in self.b.config['grippers']:
            prefix=g['model_prefix']
            def center(link):
                data=(HERE/'model/meshes'/prefix/(link+'.STL')).read_bytes()
                count=struct.unpack_from('<I',data,80)[0]
                faces=np.ndarray(count,dtype=np.dtype([('normal','<f4',3),('points','<f4',(3,3)),('attr','<u2')]),buffer=data,offset=84)['points'].reshape(-1,3)
                return (faces.min(0)+faces.max(0))/2
            centers=[center('Link7'),center('Link8')]
            def gap(q):
                positions=[]
                for j,c in zip((1,2),centers):
                    joint=root.find(f"joint[@name='{prefix}_M{j}']")
                    t=origin(joint.find('origin'));axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
                    positions.append(t[:3,3]+t[:3,:3]@(c+axis*q))
                return np.linalg.norm(positions[1]-positions[0])
            self.b.set_gripper(g['io_index'],g['on_is_open'])
            self.b.update_grippers(self.b.gripper_updated+g['animation_duration_s']/2)
            middle=self.b.grippers[prefix]
            self.assertGreater(middle,0);self.assertLess(middle,g['stroke_m'])
            self.b.update_grippers(self.b.gripper_updated+g['animation_duration_s'])
            self.assertLess(gap(self.b.grippers[prefix]),gap(0))
            self.assertAlmostEqual(gap(0)-gap(self.b.grippers[prefix]),2*g['stroke_m'],places=5)

    def test_base_frame_70mm_below_link1_and_world_geometry_preserved(self):
        root=ET.parse(URDF).getroot()
        previous={
            'right':('0.51750346 0.272 0.003','0 0 0','0 0 0.0477954'),
            'left':('1.31697555 -0.8152486 -0.613304','-1.57079632679 0 0','-1.8345 -0.6651 1.0872')}
        for i,a in enumerate(self.b.config['arms']):
            prefix=a['prefix'];joint=root.find(f"joint[@name='{prefix}_J1']")
            local=origin(joint.find('origin'))
            self.assertTrue(np.allclose(np.linalg.inv(local)[:3,3],[0,0,-.07],atol=1e-10))
            xyz,rpy,old_joint_xyz=previous[prefix]
            old_world=origin(ET.Element('origin',xyz=xyz,rpy=rpy))
            old_joint=local.copy();old_joint[:3,3]=np.fromstring(old_joint_xyz,sep=' ')
            new_world=np.array(self.b.config['base_placements'][prefix]['world_from_base'])
            self.assertTrue(np.allclose(new_world@local,old_world@old_joint,atol=1e-10))
            visual=origin(root.find(f"link[@name='{prefix}_base_link']/visual/origin"))
            self.assertTrue(np.allclose(new_world@visual,old_world,atol=1e-10))
            self.assertTrue(np.allclose(self.b.world_from_controller[i],old_world,atol=1e-10))

    def test_virtual_grasp_can_target_arm1(self):
        other=self.b.q[1].copy()
        before=self.b.arms[0].fk(self.b.q[0])
        result=self.b.request({'op':'grasp_relative','arm':0,'relative_delta_mm':[2,0,-2],
                               'speed':500,'acceleration':500,'gripper':1})
        self.assertTrue(result['ok'],result)
        self.assertTrue(np.array_equal(self.b.q[1],other))
        after=self.b.arms[0].fk(self.b.q[0])
        self.assertTrue(np.allclose(after[:3,3]-before[:3,3],[.002,0,-.002],atol=.0003))

    def test_real_feedback_stale_and_identity(self):
        self.b.config.update(real_enabled=True,joint_mapping_verified=True,gripper_io_mapping_verified=True)
        self.assertTrue(self.b.request({'op':'mode','real':True})['ok'])
        self.assertIn('STALE',self.b.joint_snapshot()[2])
        self.assertFalse(self.b.request({'op':'telemetry','arm':0,'serial':'wrong','joints_deg':[0]*6})['ok'])
        self.assertTrue(self.b.request({'op':'telemetry','arm':0,'serial':'YME7J7-M1013','joints_deg':[10]*6})['ok'])
        names,positions,_=self.b.joint_snapshot()
        self.assertIn('right_J1',names);self.assertNotIn('left_J1',names)
        self.b.live_time[0]-=2
        self.assertNotIn('right_J1',self.b.joint_snapshot()[0])
        self.assertFalse(self.b.request({'op':'jog','arm':0,'axis':0,'direction':1,'percent':10})['ok'])

    def test_virtual_linear_motion_and_cancel(self):
        before=self.b.q[1].copy();other=self.b.q[0].copy()
        target=self.b.arms[1].fk(before);target[0,3]+=.002
        r=self.b.request({'op':'move','arm':1,'pose':matrix_pose(target),'speed':30,'acceleration':30,'gripper':0})
        self.assertTrue(r['ok'],r)
        self.assertLess(np.linalg.norm(self.b.arms[1].fk(self.b.q[1])[:3,3]-target[:3,3]),.0003)
        self.assertTrue(np.array_equal(self.b.q[0],other))
        target[0,3]+=.02
        result=[]
        worker=threading.Thread(target=lambda:result.append(self.b.request({'op':'move','arm':1,'pose':matrix_pose(target),'speed':10,'acceleration':10,'gripper':0})))
        worker.start();time.sleep(.15)
        self.b.request({'op':'stop','arm':1});worker.join(10)
        self.assertFalse(worker.is_alive());self.assertFalse(result[0]['ok']);self.assertFalse(any(self.b.moving))

    def test_common_cartesian_and_joint_jog(self):
        common_rotation=self.b.world_from_controller[0][:3,:3]
        for arm_index in (0,1):
            selected_rotation=self.b.world_from_controller[arm_index][:3,:3]
            for axis in range(3):
                local=self.b.common_jog_vector(arm_index,axis,1)[:3]
                self.assertTrue(np.allclose(selected_rotation@local,common_rotation@np.eye(3)[axis]))
        before=self.b.q[1].copy()
        result=self.b.request({'op':'joint_jog','arm':1,'axis':2,'direction':1,'percent':5})
        self.assertTrue(result['ok'],result)
        self.assertGreater(self.b.q[1][2],before[2])

    def test_relative_virtual_grasp_uses_current_cad_pose(self):
        before=self.b.arms[1].fk(self.b.q[1]).copy()
        result=self.b.request({'op':'grasp_relative','arm':1,'relative_delta_mm':[2,0,-2],
                               'speed':500,'acceleration':500,'gripper':1})
        self.assertTrue(result['ok'],result)
        after=self.b.arms[1].fk(self.b.q[1])
        self.assertTrue(np.allclose(after[:3,3],before[:3,3]+np.array([.002,0,-.002]),atol=.0003))
        self.assertEqual(self.b.grippers['right'],0.)

    def test_registration_and_degenerate_gap(self):
        rng=np.random.default_rng(42);a=rng.normal(size=(8,3))*.2
        r=rotation([1,2,3],.4);t=np.array([.3,-.1,.7]);b=a@r.T+t
        estimate=fit(a,b)
        self.assertLess(max(residual(estimate,a,b)),1e-10)
        line=np.array([[0,0,0],[.035,0,0],[.07,0,0]])
        with self.assertRaises(ValueError):fit(line,line)

    def test_calibration_cli_and_apply_gate(self):
        rng=np.random.default_rng(12)
        source=rng.normal(size=(8,3))*100
        check=rng.normal(size=(3,3))*100
        shift=np.array([300,100,700])
        with tempfile.TemporaryDirectory() as directory:
            config=Path(directory)/'config.json';config.write_text(json.dumps(self.b.config))
            points=Path(directory)/'points.json'
            data=dict(unit='mm',parent='world',camera_points=source.tolist(),parent_points=(source+shift).tolist(),check_camera_points=check.tolist(),check_parent_points=(check+shift).tolist())
            points.write_text(json.dumps(data))
            command=[sys.executable,str(HERE/'calibrate.py'),str(points),'--config',str(config),'--apply']
            result=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            applied=config.read_text();self.assertTrue(json.loads(applied)['camera']['verified'])
            self.assertTrue(np.allclose(np.array(json.loads(applied)['camera']['parent_from_camera'])[:3,3],shift/1000))
            data['check_parent_points']=(check+shift+10).tolist();points.write_text(json.dumps(data))
            result=subprocess.run(command,capture_output=True,text=True)
            self.assertNotEqual(result.returncode,0);self.assertEqual(config.read_text(),applied)
            data['check_parent_points']=(check+shift).tolist();points.write_text(json.dumps(data))
            result=subprocess.run(command+['--kind','base','--base-prefix','left'],capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertTrue(json.loads(config.read_text())['base_placements']['left']['verified'])

    def test_capture_mm_to_m_and_invalid_points(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'capture.bin'
            meta=json.dumps(dict(connected=True,cloud_width=3,cloud_height=1,image_width=3,image_height=1)).encode()
            raw=np.array([[100,200,1000],[0,0,0],[float('nan'),1,2]],dtype='<f8').tobytes()
            p.write_bytes(struct.pack('<4I',0x31434756,len(meta),9,3)+meta+bytes(9)+raw)
            _,_,points=load_capture(p,1)
            self.assertEqual(points.shape,(1,3));self.assertTrue(np.allclose(points[0],[.1,.2,1]))
            p.write_bytes(p.read_bytes()[:-1])
            with self.assertRaises(ValueError):load_capture(p,1)

if __name__=='__main__':unittest.main(verbosity=2)
