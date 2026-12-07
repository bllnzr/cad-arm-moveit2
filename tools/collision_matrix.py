"""Compute the SRDF self-collision matrix (like MoveIt Setup Assistant) with FCL.

    xacro rob_rnd_2_description/urdf/rob_rnd_2.urdf.xacro > /tmp/rob.urdf
    python3 tools/collision_matrix.py /tmp/rob.urdf rob_rnd_2_description/meshes 20000

Needs numpy, trimesh, python-fcl.

Reasons: Adjacent (parent/child), Default (colliding in the zero pose), Never (no contact in N random samples).
"""
import sys, itertools, numpy as np, fcl
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from robkin import Robot

urdf, meshes, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
r = Robot(urdf, meshes)
names = list(r.links)
objs = {}
for k, m in r.links.items():
    bvh = fcl.BVHModel(); bvh.beginModel(len(m.vertices), len(m.faces)); bvh.addSubModel(m.vertices, m.faces); bvh.endModel()
    objs[k] = fcl.CollisionObject(bvh, fcl.Transform())

def colliding_pairs(q):
    P = r.fk(q); hits = set()
    for k, o in objs.items():
        o.setTransform(fcl.Transform(P[k][:3, :3], P[k][:3, 3]))
    for a, b in itertools.combinations(names, 2):
        if fcl.collide(objs[a], objs[b], fcl.CollisionRequest(), fcl.CollisionResult()):
            hits.add((a, b))
    return hits

# adjacency (through fixed joints too)
parent = {j['child']: j['parent'] for j in r.joints}
def geom_parent(l):
    p = parent.get(l)
    while p is not None and p not in r.links: p = parent.get(p)
    return p
adjacent = {tuple(sorted((l, geom_parent(l)))) for l in names if geom_parent(l)}

default = {tuple(sorted(p)) for p in colliding_pairs({})}
rng = np.random.default_rng(0)
ever = {}
for i in range(n):
    q = {}
    for j in r.joints:
        if j['type'] == 'continuous': q[j['name']] = rng.uniform(-np.pi, np.pi)
        elif j['type'] in ('revolute', 'prismatic'): q[j['name']] = rng.uniform(j['lo'], j['hi'])
    for p in colliding_pairs(q):
        p = tuple(sorted(p)); ever[p] = ever.get(p, 0) + 1

print(f"# samples={n}")
for a, b in itertools.combinations(sorted(names), 2):
    p = (a, b)
    if p in adjacent: reason = 'Adjacent'
    elif p in default: reason = 'Default'
    elif p not in ever: reason = 'Never'
    elif ever[p] == n: reason = 'Always'
    else: reason = None
    print(f"{a} {b} {reason} {ever.get(p, 0)}")
