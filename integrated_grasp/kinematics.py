"""URDF FK/IK in metres/radians; controller task poses use mm and intrinsic ZYZ degrees."""
import warnings
import xml.etree.ElementTree as ET
import numpy as np


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle)*k + (1-np.cos(angle))*(k@k)


def origin(element):
    t = np.eye(4)
    if element is not None:
        t[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
        r, p, y = np.fromstring(element.get('rpy', '0 0 0'), sep=' ')
        t[:3, :3] = rotation([0,0,1], y) @ rotation([0,1,0], p) @ rotation([1,0,0], r)
    return t


def pose_matrix(pose):
    p = np.asarray(pose, dtype=float)
    if p.shape != (6,) or not np.isfinite(p).all():
        raise ValueError('Pose must contain six finite values')
    t = np.eye(4)
    t[:3, 3] = p[:3]/1000
    a,b,c = np.deg2rad(p[3:])
    t[:3,:3] = rotation([0,0,1], a) @ rotation([0,1,0], b) @ rotation([0,0,1], c)
    return t


def matrix_pose(t):
    r = t[:3,:3]
    b = np.arccos(np.clip(r[2,2], -1, 1))
    if abs(np.sin(b)) > 1e-7:
        a, c = np.arctan2(r[1,2],r[0,2]), np.arctan2(r[2,1],-r[2,0])
    else:
        a = np.arctan2(r[1,0],r[0,0]); c = 0
        if b > np.pi/2: a = np.arctan2(-r[1,0],-r[0,0])
    return np.r_[t[:3,3]*1000, np.rad2deg([a,b,c])].tolist()


def rotation_error(target, actual):
    r = target @ actual.T
    angle = np.arccos(np.clip((np.trace(r)-1)/2, -1, 1))
    if angle < 1e-7:
        return np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])/2
    if np.pi-angle < 1e-5:
        values, vectors = np.linalg.eigh((r+np.eye(3))/2)
        return vectors[:,np.argmax(values)]*angle
    return np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])*angle/(2*np.sin(angle))


class Arm:
    def __init__(self, urdf, prefix, configuration):
        root = ET.parse(urdf).getroot()
        self.joints = [root.find(f"joint[@name='{prefix}_J{i}']") for i in range(1,7)]
        self.origins = [origin(j.find('origin')) for j in self.joints]
        self.axes = [np.fromstring(j.find('axis').get('xyz'), sep=' ') for j in self.joints]
        self.lower = np.array([float(j.find('limit').get('lower')) for j in self.joints])
        self.upper = np.array([float(j.find('limit').get('upper')) for j in self.joints])
        self.sign = np.array(configuration['sign'], dtype=float)
        self.offset = np.deg2rad(configuration['offset_deg'])
        if self.sign.shape != (6,) or not np.isin(self.sign, [-1,1]).all() or self.offset.shape != (6,) or not np.isfinite(self.offset).all():
            raise ValueError('Invalid joint mapping')
        self.base = np.array(configuration['cad_base_from_controller_base'], dtype=float)
        self.tool = np.array(configuration['cad_link6_from_tcp'], dtype=float)
        validate_transform(self.base); validate_transform(self.tool)

    def cad(self, q):
        return self.sign*np.asarray(q)+self.offset

    def fk(self, q):
        t = np.eye(4)
        for o, axis, value in zip(self.origins,self.axes,self.cad(q)):
            r = np.eye(4); r[:3,:3] = rotation(axis,value)
            t = t @ o @ r
        return np.linalg.inv(self.base) @ t @ self.tool

    def ik(self, target, start):
        q = np.array(start, dtype=float)
        lo, hi = sorted_limits((self.lower-self.offset)/self.sign,(self.upper-self.offset)/self.sign)
        def error(q):
            t = self.fk(q)
            return np.r_[target[:3,3]-t[:3,3], rotation_error(target[:3,:3],t[:3,:3])*.3]
        for _ in range(180):
            e = error(q)
            if np.linalg.norm(e[:3]) < .0003 and np.linalg.norm(e[3:]) < .0005:
                return q
            jac = np.column_stack([(error(q+np.eye(6)[i]*1e-5)-e)/1e-5 for i in range(6)])
            dq = -jac.T @ np.linalg.solve(jac@jac.T+np.eye(6)*1e-5,e)
            q = np.clip(q+np.clip(dq,-.15,.15),lo,hi)
        raise ValueError('IK failed: target unreachable, near singularity, or CAD/TCP mapping incorrect')


def sorted_limits(a,b):
    return np.minimum(a,b),np.maximum(a,b)


def validate_transform(value):
    m = np.asarray(value,dtype=float)
    if m.shape != (4,4) or not np.isfinite(m).all() or not np.allclose(m[3],[0,0,0,1]) or not np.allclose(m[:3,:3].T@m[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(m[:3,:3]),1):
        raise ValueError('Expected a finite SE(3) transform')
    return m
