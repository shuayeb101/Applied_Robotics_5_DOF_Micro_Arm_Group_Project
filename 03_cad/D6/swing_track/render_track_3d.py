"""3D views of SwingTrack_v1 on Foot_v2_wide -> swing_track_3d.png. AI-assisted (Claude Code)."""
import sys, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from pathlib import Path
D6=str(Path(__file__).resolve().parents[1])
sys.path.insert(0, D6+"/sim_model"); import arm_model as am
d=[x for x in am.DESIGNS if x.key=="D6"][0]
if not d.parts: d.build()
P={p.name:p for p in d.parts}
track=trimesh.load(D6+"/stl/SwingTrack_v1.stl")
foot=P["Foot_v2_wide"].mesh; servo=P["servo_base"].mesh
sw=[p.mesh.copy() for p in P.values() if p.link=="swing" and "servo" not in p.name]
swing_parts=[]
for p in P.values():
    if p.link=="swing":
        m=p.mesh.copy(); m.apply_transform(am.tr(0,0,am.SWING_Z)); swing_parts.append((p.name,m))
print([n for n,_ in swing_parts])
L=np.array([0.4,-0.6,0.8]); L/=np.linalg.norm(L)
BUF={}
def add(ax,m,c,a=1.0,dz=0,clip=None):
    m=m.copy(); m.apply_translation([0,0,dz])
    if clip:
        b=trimesh.creation.box(extents=[2*clip,2*clip,200]); m=trimesh.boolean.intersection([m,b],engine="manifold")
    t=m.vertices[m.faces]; n=m.face_normals
    s=0.4+0.6*np.clip(n@L,0,1)
    col=np.array(matplotlib.colors.to_rgb(c))[None,:]*s[:,None]
    BUF.setdefault(id(ax),[ax,[],[]]); BUF[id(ax)][1].append(t); BUF[id(ax)][2].append(np.c_[col,np.full(len(t),a)])
def flush():
    for ax,ts,cs in BUF.values():
        ax.add_collection3d(Poly3DCollection(np.concatenate(ts),facecolors=np.concatenate(cs),edgecolors='none'))
def setup(ax,lim,zr,el=25,az=-60,title=""):
    ax.set_xlim(*lim);ax.set_ylim(*lim);ax.set_zlim(*zr);ax.set_box_aspect((1,1,(zr[1]-zr[0])/(lim[1]-lim[0])))
    ax.view_init(el,az);ax.set_axis_off();ax.set_title(title,fontsize=11)
CL=38
fig=plt.figure(figsize=(14,11))
ax=fig.add_subplot(221,projection='3d'); add(ax,track,'#e0569b'); setup(ax,(-22,22),(0,34),title="1. SwingTrack_v1 on its own")
ax=fig.add_subplot(222,projection='3d'); add(ax,foot,'#9aa4ad',clip=CL); add(ax,servo,'#2b6cb0'); add(ax,track,'#e0569b'); setup(ax,(-40,40),(0,40),el=30,title="2. Fitted on Foot_v2_wide over the base SG90")
ax=fig.add_subplot(223,projection='3d'); add(ax,foot,'#9aa4ad',clip=CL); add(ax,servo,'#2b6cb0'); add(ax,track,'#e0569b')
for n,m in swing_parts:
    if 'servo' in n or 'shoulder' in n: continue
    add(ax,m,'#f0a500',dz=25)
setup(ax,(-45,45),(0,90),el=20,title="3. Swing_v3 lowers onto it (exploded 25 mm)")
ax=fig.add_subplot(224,projection='3d'); add(ax,foot,'#9aa4ad',clip=CL); add(ax,servo,'#2b6cb0'); add(ax,track,'#e0569b')
for n,m in swing_parts:
    if 'servo' in n or 'shoulder' in n: continue
    add(ax,m,'#f0a500',a=0.3)
setup(ax,(-30,30),(0,50),el=12,az=-70,title="4. Assembled: disc rim sits 0.3 mm above the ring")
fig.text(0.5,0.02,"Pink = SwingTrack_v1   Blue = base SG90   Grey = Foot_v2_wide   Orange = Swing_v3 + lid",ha='center',fontsize=11)
flush(); plt.tight_layout(); fig.savefig(D6+"/swing_track/swing_track_3d.png",dpi=110)
