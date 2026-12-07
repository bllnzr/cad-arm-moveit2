"""Minimal URDF kinematics + mesh rendering for rob_rnd_2 (numpy/trimesh/matplotlib)."""
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, trimesh

def rot(axis, q):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis)
    K = np.array([[0,-axis[2],axis[1]],[axis[2],0,-axis[0]],[-axis[1],axis[0],0]])
    return np.eye(3) + np.sin(q)*K + (1-np.cos(q))*K@K

def rpy(r,p,y):
    return rot([0,0,1],y)@rot([0,1,0],p)@rot([1,0,0],r)

def T(R=np.eye(3), t=(0,0,0)):
    M=np.eye(4); M[:3,:3]=R; M[:3,3]=t; return M

class Robot:
    def __init__(self, urdf, mesh_dir):
        root = ET.parse(urdf).getroot()
        self.links = {}
        self.all_links = [l.get('name') for l in root.findall('link')]
        for l in root.findall('link'):
            v = l.find('visual')
            if v is None:
                continue
            o = v.find('origin'); xyz=[float(x) for x in o.get('xyz').split()]; r=[float(x) for x in o.get('rpy','0 0 0').split()]
            m = v.find('geometry/mesh'); fn = m.get('filename').split('/')[-1]; sc=[float(x) for x in m.get('scale','1 1 1').split()]
            mesh = trimesh.load(Path(mesh_dir)/fn); mesh.apply_scale(sc)
            mesh.apply_transform(T(rpy(*r), xyz))
            self.links[l.get('name')] = mesh
        self.joints = []
        for j in root.findall('joint'):
            o=j.find('origin'); xyz=[float(x) for x in o.get('xyz').split()]; r=[float(x) for x in o.get('rpy','0 0 0').split()]
            ax=j.find('axis'); axis=[float(x) for x in ax.get('xyz').split()] if ax is not None else [1,0,0]
            lim=j.find('limit'); lo=hi=None
            if lim is not None and lim.get('lower') is not None: lo,hi=float(lim.get('lower')),float(lim.get('upper'))
            self.joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                                    child=j.find('child').get('link'), T=T(rpy(*r),xyz), axis=np.array(axis), lo=lo, hi=hi))
        children = {j['child'] for j in self.joints}
        self.root = [l for l in self.all_links if l not in children][0]
        self.movable = [j['name'] for j in self.joints if j['type']!='fixed']

    def fk(self, q=None):
        q = q or {}
        poses = {self.root: np.eye(4)}
        pending = list(self.joints)
        while pending:
            for j in list(pending):
                if j['parent'] in poses:
                    v = q.get(j['name'], 0.0)
                    if j['type'] in ('revolute','continuous'): M = T(rot(j['axis'], v))
                    elif j['type']=='prismatic': M = T(t=j['axis']/np.linalg.norm(j['axis'])*v)
                    else: M = np.eye(4)
                    poses[j['child']] = poses[j['parent']] @ j['T'] @ M
                    pending.remove(j)
        return poses

def render(robot, q, ax, colors=None, light=(0.4, -0.6, 0.8), alpha=1.0, zorder=1):
    """Draw the robot with flat shading on a matplotlib 3D axis (one depth-sorted collection)."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    P = robot.fk(q)
    L = np.asarray(light, float); L /= np.linalg.norm(L)
    tris, fcs = [], []
    for name, mesh in robot.links.items():
        M = P[name]
        v = (M[:3,:3] @ mesh.vertices.T).T + M[:3,3]
        tri = v[mesh.faces]
        n = np.cross(tri[:,1]-tri[:,0], tri[:,2]-tri[:,0]); nn = np.linalg.norm(n,axis=1,keepdims=True); nn[nn==0]=1; n/=nn
        base = np.array((colors or {}).get(name, (0.80,0.82,0.85)))
        shade = 0.35 + 0.65*np.clip(np.abs(n@L),0,1)
        tris.append(tri); fcs.append(np.clip(base[None,:]*shade[:,None],0,1))
    tri = np.concatenate(tris); fc = np.concatenate(fcs)
    pc = Poly3DCollection(tri, facecolors=fc, edgecolors=fc, linewidths=0.2, alpha=alpha, zorder=zorder)
    ax.add_collection3d(pc)
    return P
