#!/usr/bin/env python3
"""Hình 2.2.1. Sơ đồ khâu–khớp SR5 có ký hiệu đầu kẹp ở khâu cuối."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

ROOT = Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parents[1]/'trajectory/tee'))
from analyze import Robot

INK='#203345';GREY='#8295a4'
COLORS=['#70869a','#8d63b8','#277db8','#159587','#dc9540','#7857aa','#42556c']
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'text.color':INK,'svg.fonttype':'none'})


def main():
    robot=Robot();qdeg=np.array([0,30,-60,0,-90,0]);_,_,links=robot.fk_jacobian(np.deg2rad(qdeg))
    centers=np.array([links[f'xMateSR5_link{i}'][:3,3]*1000 for i in range(1,7)])
    axes=[]
    for joint in robot.chain:
        if joint.get('type')=='revolute':
            parent=links[joint.find('parent').get('link')]
            axes.append(parent[:3,:3]@np.fromstring(joint.find('axis').get('xyz'),sep=' '))
    axes=np.array(axes)
    assert np.allclose(np.linalg.norm(axes,axis=1),1)
    assert np.allclose(centers[0],centers[1])
    h=np.array([np.sqrt(3)/2,.5,0]);depth=np.array([-.5*np.cos(.45),np.sqrt(3)/2*np.cos(.45),-np.sin(.45)])
    B=np.vstack([h,np.cross(h,depth),depth])
    def p(v):return np.asarray(v)@B.T
    fig=plt.figure(figsize=(10,8),facecolor='white')
    ax=fig.add_axes([.02,.02,.96,.96]);ax.set_aspect('equal');ax.axis('off')
    ax.set_xlim(-95,745);ax.set_ylim(-65,675)
    def line(a,b,color,lw=5,style='-',z=3):
        pts=p(np.array([a,b]));ax.plot(pts[:,0],pts[:,1],color=color,lw=lw,ls=style,solid_capstyle='round',zorder=z)
    def revolute(center,axis,index):
        # The cylinder rims lie in planes normal to the joint axis.
        helper=np.array([1.,0,0]) if abs(axis[0])<.8 else np.array([0.,1,0])
        u=np.cross(axis,helper);u/=np.linalg.norm(u);v=np.cross(axis,u)
        radius=20 if index!=0 else 16;half=35 if index!=0 else 28
        t=np.linspace(0,2*np.pi,49)
        rings=[center+s*half*axis+radius*(np.cos(t)[:,None]*u+np.sin(t)[:,None]*v) for s in [-1,1]]
        # A projected convex cylinder silhouette, then the two rim ellipses.
        pts=p(np.vstack(rings))[:,:2]
        from scipy.spatial import ConvexHull
        hull=ConvexHull(pts)
        ax.add_patch(Polygon(pts[hull.vertices],fc='#eef3f7',ec=COLORS[index+1],lw=1.4,zorder=6+index*.05))
        for ring in rings:
            xy=p(ring);ax.plot(xy[:,0],xy[:,1],color=COLORS[index+1],lw=.9,zorder=7+index*.05)
    J1,J2,J3,J4,J5,J6=centers
    upper=J2+links['xMateSR5_link2'][:3,:3]@np.array([0,0,400])
    fore=J3+links['xMateSR5_link3'][:3,:3]@np.array([0,0,400])
    base=np.zeros(3)
    line(base,J1,COLORS[0],8)
    line(J2,upper,COLORS[2],8);line(upper,J3,COLORS[2],8)
    line(J3,fore,COLORS[3],8);line(fore,J4,COLORS[3],8)
    line(J4,J5,COLORS[4],8);line(J5,J6,COLORS[5],8)
    # Draw a schematic gripper in the flange frame. Dimensions are illustrative.
    flange_rotation = links['xMateSR5_link6'][:3, :3]
    stem_end = J6 + flange_rotation @ np.array([0, 0, 72])
    jaw_span = 22 * flange_rotation[:, 0]
    jaw_depth = 19 * flange_rotation[:, 2]
    left = stem_end - jaw_span
    right = stem_end + jaw_span
    for start, end in (
        (J6, stem_end),
        (left, right),
        (left, left + jaw_depth),
        (right, right + jaw_depth),
    ):
        line(start, end, COLORS[6], lw=3.2)

    # Fixed base symbol at world origin.
    O=p(base)[:2]
    ax.add_patch(Polygon([O+[-48,0],O+[48,0],O+[68,-24],O+[-68,-24]],fc='#e1e8ee',ec=INK,lw=1,zorder=5))
    for xx in np.arange(-58,65,18):ax.plot([xx,xx-14],[-26,-43],color=GREY,lw=.7)

    # Place the J1 symbol near the base, along the actual joint axis.
    symbolic=base+np.array([0,0,50])
    for i,(center,axis) in enumerate(zip(centers,axes)):
        revolute(symbolic if i==0 else center,axis,i)

    output = ROOT / 'results'
    output.mkdir(exist_ok=True)
    for ext in ('svg','png'):
        fig.savefig(output / f'hinh_2_2_1_dau_kep.{ext}',dpi=200,bbox_inches='tight',pad_inches=.2)


if __name__ == '__main__':
    main()
