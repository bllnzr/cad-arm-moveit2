"""Render a planned demo (from plan_demo.py) to PNG frames using the CAD meshes.

    xacro rob_rnd_2_description/urdf/rob_rnd_2.urdf.xacro > /tmp/rob.urdf
    python3 tools/render_demo.py /tmp/rob.urdf rob_rnd_2_description/meshes demo.json frames/
    ffmpeg -framerate 12 -i frames/f%04d.png docs/img/demo.gif

Needs numpy, scipy, trimesh, matplotlib.
"""
import sys, json, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from robkin import Robot, render
from scipy.spatial.transform import Rotation as Rot
urdf, meshes, traj, out = sys.argv[1:5]
mode = sys.argv[5] if len(sys.argv)>5 else 'gif'
r = Robot(urdf, meshes); segs = json.load(open(traj))
COL = {n:(0.78,0.80,0.84) for n in r.links}; COL['claw_1']=(0.95,0.55,0.30); COL['base_link']=(0.42,0.45,0.50)
XL,YL,ZL = (-0.7,1.6),(-0.4,2.2),(-0.27,1.75)
def interp(points, t):
    ts=[p['t'] for p in points]; i=np.searchsorted(ts,t); i=min(max(i,1),len(ts)-1)
    a,b=points[i-1],points[i]; w=0 if b['t']==a['t'] else np.clip((t-a['t'])/(b['t']-a['t']),0,1)
    return {k:a['q'][k]+(b['q'][k]-a['q'][k])*w for k in a['q']}
# build frame list: (q dict, target, label, trail flag)
fps, speed = 12, 2.0
frames=[]; q={}; tgt=None; k=0
labels=[]
for s in segs:
    if s['kind']=='arm' and s['target'] is not None: k+=1; lab=f'IK target {k}/3  ·  plan with RRTConnect'; tgt=s
    elif s['kind']=='arm': lab='Return home'; tgt=None
    else: lab='Claw'
    T=s['points'][-1]['t']; nf=max(2,int(T/speed*fps))
    for t in np.linspace(0,T,nf):
        q=dict(q); q.update(interp(s['points'],t)); frames.append((dict(q),tgt,lab))
    for _ in range(int(fps*0.4) if s['kind']=='arm' else 1): frames.append((dict(q),tgt,lab))
if mode=='keys':
    idx=[i for i in range(len(frames)) if i==len(frames)-1 or frames[i][2]!=frames[i+1][2]]
    frames=[frames[i] for i in idx]
print('frames',len(frames))
trail=[]
for fi,(qq,tg,lab) in enumerate(frames):
    fig=plt.figure(figsize=(6.4,4.8),dpi=100); ax=fig.add_axes([-0.22,-0.26,1.44,1.50],projection='3d')
    ax.set_xlim(*XL); ax.set_ylim(*YL); ax.set_zlim(*ZL); ax.set_box_aspect((XL[1]-XL[0],YL[1]-YL[0],ZL[1]-ZL[0])); ax.set_axis_off(); ax.computed_zorder=False
    ax.view_init(elev=22, azim=-58)
    gx,gy=np.meshgrid(np.linspace(*XL,13),np.linspace(*YL,15))
    ax.plot_wireframe(gx,gy,np.full_like(gx,-0.263),color=(0.86,0.87,0.89),linewidth=0.5,zorder=0)
    P=render(r,qq,ax,colors=COL,zorder=1)
    tcp=P['tcp'][:3,3]
    if tg is not None:
        p=np.array(tg['target']); ax.scatter(*p,s=70,color='#e8834e',depthshade=False,edgecolors='white',linewidths=1.2,zorder=10)
        R=Rot.from_quat(tg['quat']).as_matrix()
        for c,col in zip(range(3),['#d9534f','#3fa34d','#2f6fd6']): ax.plot(*np.c_[p,p+0.18*R[:,c]],color=col,lw=2,zorder=3)
    if fi>0 and lab!=frames[fi-1][2] and not lab.startswith('Claw'): trail=[]
    if lab.startswith('IK') or lab.startswith('Return'): trail.append(tcp)
    if len(trail)>1: tr=np.array(trail[-60:]); ax.plot(tr[:,0],tr[:,1],tr[:,2],color='#2f6fd6',lw=1.4,alpha=0.8,zorder=2)
    fig.text(0.03,0.93,'MoveIt 2  ·  KDL IK  ·  OMPL',fontsize=9,color='#3fa34d',fontweight='bold',family='Inter')
    fig.text(0.03,0.875,lab,fontsize=12,color='#15171a',family='Inter',fontweight='semibold')
    fig.text(0.97,0.03,'rob_rnd_2 · custom 6-DOF arm from Fusion 360 CAD',fontsize=8,color='#7a7f87',ha='right',family='Inter')
    fig.savefig(f'{out}/f{fi:04d}.png',facecolor='white'); plt.close(fig)
