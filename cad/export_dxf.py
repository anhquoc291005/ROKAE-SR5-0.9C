#!/usr/bin/env python3
"""Orthographic DXF from original SR5 visual STL meshes at a specified pose.
Vector silhouette/crease edges, with approximate visibility from a depth buffer.
Modelspace units are mm; no reconstruction of manufacturing features.
"""
from pathlib import Path
import sys, os, json, hashlib, xml.etree.ElementTree as ET
os.environ.setdefault('MPLCONFIGDIR','/tmp/weldcom-matplotlib')
import numpy as np
from scipy.spatial.transform import Rotation
from numba import njit
import ezdxf
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
ROOT=Path(__file__).resolve().parent
WORK=ROOT.parents[1]
Q=np.deg2rad([0,30,-60,0,-90,0])
PIXEL=.3


def transform(origin):
 t=np.eye(4)
 if origin is not None:
  t[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')*1000
  t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
 return t


def load_meshes():
 urdf=ET.parse(WORK/'sr5_v_welding_demo/generated/sr5_torch.urdf').getroot()
 frames={'world':np.eye(4)}
 pending=list(urdf.findall('joint'))
 while pending:
  for j in list(pending):
   parent=j.find('parent').get('link')
   if parent not in frames:continue
   T=transform(j.find('origin'))
   if j.get('type')=='revolute':
    axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
    turn=np.eye(4);turn[:3,:3]=Rotation.from_rotvec(axis*Q[int(j.get('name')[-1])-1]).as_matrix()
    T=T@turn
   frames[j.find('child').get('link')]=frames[parent]@T
   pending.remove(j)
 meshes=[];sources=[]
 dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')])
 for link in urdf.findall('link'):
  if not link.get('name').startswith('xMateSR5_'):continue
  for visual in link.findall('visual'):
   mesh=visual.find('geometry/mesh')
   if mesh is None:continue
   path=Path(mesh.get('filename').removeprefix('file://'))
   data=path.read_bytes();n=int.from_bytes(data[80:84],'little')
   tris=np.frombuffer(data,dtype=dtype,offset=84,count=n)['v'].astype(float)
   scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')*1000
   T=frames[link.get('name')]@transform(visual.find('origin'))
   tris=(tris*scale)@T[:3,:3].T+T[:3,3]
   vertices,inverse=np.unique(np.round(tris.reshape(-1,3),6),axis=0,return_inverse=True)
   faces=inverse.reshape(-1,3)
   tri=vertices[faces]
   normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
   norm=np.linalg.norm(normals,axis=1)
   valid=norm>1e-10;faces=faces[valid];normals=normals[valid]/norm[valid,None]
   raw=np.sort(np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]),axis=1)
   faceids=np.tile(np.arange(len(faces)),3)
   edges,idx,inv,count=np.unique(raw,axis=0,return_index=True,return_inverse=True,return_counts=True)
   first=faceids[idx];second=first.copy()
   for k,edge_id in enumerate(inv):second[edge_id]=faceids[k]
   meshes.append(dict(name=link.get('name'),v=vertices,f=faces,n=normals,e=edges,first=first,second=second,count=count))
   sources.append(dict(path=str(path.relative_to(WORK)),sha256=hashlib.sha256(data).hexdigest(),triangles=n))
 return meshes,frames,sources


@njit
def raster(triangles,origin,pixel,width,height):
 depth=np.full((height,width),-1e30)
 for t in triangles:
  p=(t[:,:2]-origin)/pixel
  x0=max(0,int(np.floor(np.min(p[:,0]))));x1=min(width-1,int(np.ceil(np.max(p[:,0]))))
  y0=max(0,int(np.floor(np.min(p[:,1]))));y1=min(height-1,int(np.ceil(np.max(p[:,1]))))
  den=(p[1,1]-p[2,1])*(p[0,0]-p[2,0])+(p[2,0]-p[1,0])*(p[0,1]-p[2,1])
  if abs(den)<1e-10:continue
  for y in range(y0,y1+1):
   for x in range(x0,x1+1):
    a=((p[1,1]-p[2,1])*(x-p[2,0])+(p[2,0]-p[1,0])*(y-p[2,1]))/den
    b=((p[2,1]-p[0,1])*(x-p[2,0])+(p[0,0]-p[2,0])*(y-p[2,1]))/den
    c=1-a-b
    if a>=-1e-6 and b>=-1e-6 and c>=-1e-6:
     z=a*t[0,2]+b*t[1,2]+c*t[2,2]
     if z>depth[y,x]:depth[y,x]=z
 return depth


def view_edges(meshes,basis):
 alltris=np.concatenate([(m['v']@basis.T)[m['f']] for m in meshes])
 lower=alltris[:,:,:2].min(axis=(0,1))-2
 upper=alltris[:,:,:2].max(axis=(0,1))+2
 size=np.ceil((upper-lower)/PIXEL).astype(int)+1
 depth=raster(alltris,lower,PIXEL,int(size[0]),int(size[1]))
 lines=[]
 for m in meshes:
  dot=m['n']@basis[2]
  silhouette=(dot[m['first']]*dot[m['second']]<=0)
  sharp=np.sum(m['n'][m['first']]*m['n'][m['second']],axis=1)<np.cos(np.deg2rad(35))
  candidates=m['e'][silhouette|sharp|(m['count']!=2)]
  for edge in candidates:
   a,b=(m['v'][edge]@basis.T)
   length=np.linalg.norm(b[:2]-a[:2])
   if length<.08:continue
   steps=max(2,int(np.ceil(length/(PIXEL*.7)))+1)
   points=np.linspace(a,b,steps)
   xy=np.rint((points[:,:2]-lower)/PIXEL).astype(int)
   # Minimum in a local 3x3 neighborhood keeps contour edges on the surface
   # despite raster rounding; this is approximate, not an exact CAD HLR.
   local=[]
   for dy in [-1,0,1]:
    for dx in [-1,0,1]:local.append(depth[np.clip(xy[:,1]+dy,0,size[1]-1),np.clip(xy[:,0]+dx,0,size[0]-1)])
   z=np.min(local,axis=0)
   visible=points[:,2]>=z-.25
   changes=np.diff(np.r_[False,visible,False].astype(int))
   for start,stop in zip(np.flatnonzero(changes==1),np.flatnonzero(changes==-1)):
    if stop-start<2:continue
    line=points[[start,stop-1],:2]
    if np.linalg.norm(line[1]-line[0])>.08:lines.append((m['name'],line))
 return lines,alltris[:,:,:2].min(axis=(0,1)),alltris[:,:,:2].max(axis=(0,1))


def main():
 meshes,frames,sources=load_meshes()
 doc=ezdxf.new('R2010',setup=True);doc.units=4
 doc.header['$INSUNITS']=4;doc.header['$MEASUREMENT']=1
 for layer,color,weight in [('FRAME',7,35),('TEXT',7,25),('DIMENSIONS',7,18),('JOINT_CENTERS',4,13)]:
  doc.layers.new(layer,dxfattribs={'color':color,'lineweight':weight})
 for m in meshes:doc.layers.new(m['name'],dxfattribs={'color':7,'lineweight':25})
 msp=doc.modelspace()
 fig,ax=plt.subplots(figsize=(16.54,11.7));ax.set_aspect('equal');ax.set_xlim(0,2970);ax.set_ylim(0,2100);ax.axis('off')
 def line(a,b,layer='FRAME',color='#1b2933',lw=.7):
  msp.add_line(a,b,dxfattribs={'layer':layer});ax.plot([a[0],b[0]],[a[1],b[1]],color=color,lw=lw)
 def text(s,p,height=18):
  msp.add_text(s,dxfattribs={'height':height,'insert':p,'layer':'TEXT'})
  ax.text(*p,s,fontsize=height*.39,color='#182c39',va='baseline',family='DejaVu Sans')
 def dimension(p1,p2,base,angle):
  msp.add_linear_dim(base=base,p1=p1,p2=p2,angle=angle,dimstyle='EZDXF',override={
   'dimtxt':17,'dimasz':10,'dimgap':6,'dimexo':6,'dimexe':9,'dimdec':1,'dimlfac':1},dxfattribs={'layer':'DIMENSIONS'}).render()
  if angle==0:
   a=(p1[0],base[1]);b=(p2[0],base[1]);value=abs(p2[0]-p1[0])
  else:
   a=(base[0],p1[1]);b=(base[0],p2[1]);value=abs(p2[1]-p1[1])
  ax.plot([p1[0],a[0]],[p1[1],a[1]],color='#657783',lw=.5)
  ax.plot([p2[0],b[0]],[p2[1],b[1]],color='#657783',lw=.5)
  ax.annotate('',xy=a,xytext=b,arrowprops={'arrowstyle':'<->','color':'#657783','lw':.6})
  mid=(np.array(a)+b)/2
  ax.text(mid[0]+(10 if angle else 0),mid[1]+(0 if angle else 10),f'{value:.1f}',fontsize=7,rotation=angle,ha='center')
 for a,b in [((35,35),(2935,35)),((2935,35),(2935,2065)),((2935,2065),(35,2065)),((35,2065),(35,35))]:line(a,b)
 views=[('DUNG: X-Z / nhin tu -Y',np.array([[1,0,0],[0,0,1],[0,-1,0]]),np.array([460,1030.])),
        ('BANG: X-Y / nhin tu +Z',np.eye(3),np.array([460,480.])),
        ('CANH: Y-Z / nhin tu +X',np.array([[0,1,0],[0,0,1],[1,0,0]]),np.array([2080,1030.]))]
 reports=[]
 for title,basis,shift in views:
  lines,lo,hi=view_edges(meshes,basis)
  print(title,len(lines),flush=True)
  for name,seg in lines:msp.add_line(*(seg+shift),dxfattribs={'layer':name})
  ax.add_collection(LineCollection([seg+shift for _,seg in lines],colors='#182c39',linewidths=.5))
  text(title,(shift[0]+lo[0],shift[1]+hi[1]+100),22)
  dimension(tuple(lo+shift),tuple([hi[0]+shift[0],lo[1]+shift[1]]),tuple([shift[0],lo[1]+shift[1]-55]),0)
  if 'BANG' not in title:
   dimension(tuple(lo+shift),tuple([lo[0]+shift[0],hi[1]+shift[1]]),tuple([lo[0]+shift[0]-60,shift[1]]),90)
  for i in range(1,7):
   p=(frames[f'xMateSR5_link{i}'][:3,3]@basis.T)[:2]+shift
   msp.add_circle(p,4,dxfattribs={'layer':'JOINT_CENTERS'})
  reports.append(dict(view=title,bounds_min_mm=lo.tolist(),bounds_max_mm=hi.tolist(),visible_segments=len(lines)))
 text('ROKAE SR5-5/0.9C - BAN VE HINH CHIEU LAP RAP',(75,1990),36)
 notes=['GHI CHU', '1. Don vi: mm; hinh hoc trong Modelspace ty le 1:1.',
        '2. Tu the URDF: q = [0, 30, -60, 0, -90, 0] do.',
        '3. Robot tran: de + 6 khau; khong kem mo / camera.',
        '4. Net bao va canh dac trung trich tu STL visual.',
        '5. Net khuat duoc loai xap xi; buoc raster 0.3 mm.',
        '6. Kich thuoc la kich thuoc bao tai tu the nay.',
        '7. Dung tham khao bo tri; khong phai ban ve che tao.',
        '8. Ba hinh chieu ghi ro truc va huong nhin.']
 for i,s in enumerate(notes):text(s,(1650,800-i*45),26 if i==0 else 22)
 line((35,135),(2935,135));line((2000,35),(2000,135))
 text('SR5 / HINH CHIEU 2D TU MO HINH STL',(75,94),25)
 text('DXF R2010 | mm | Khung in A2 ty le 1:5',(75,58),18)
 text('Ngay: 05/12/2026   |   Ma: SR5-2D-001',(2040,94),18)
 text('Kich thuoc danh nghia: tham khao mesh',(2040,58),17)
 doc.layers.new('VIEWPORTS',dxfattribs={'plot':0})
 layout=doc.layouts.new('A2_1_5')
 layout.page_setup(size=(594,420),margins=(0,0,0,0),units='mm')
 layout.add_viewport(center=(297,210),size=(594,420),view_center_point=(1485,1050),view_height=2100,dxfattribs={'layer':'VIEWPORTS'})
 path=ROOT/'SR5_ba_hinh_chieu_mm.dxf';doc.saveas(path)
 reread=ezdxf.readfile(path);audit=reread.audit()
 assert not audit.has_errors
 assert reread.units==4
 for entity in reread.modelspace().query('LINE'):
  assert entity.dxf.start.z==0 and entity.dxf.end.z==0
 allvertices=np.concatenate([m['v'] for m in meshes])
 report=dict(source='ROKAE SR5 visual STL + URDF transforms',q_deg=np.rad2deg(Q).tolist(),units='mm',
  mesh_bbox_min_mm=allvertices.min(axis=0).tolist(),mesh_bbox_max_mm=allvertices.max(axis=0).tolist(),
  views=reports,sources=sources,dxf_audit_errors=len(audit.errors),dxf_audit_fixes=len(audit.fixes),
  note='Approximate hidden-line visibility; original projected vector edges retained. Raster spacing is not a manufacturing tolerance.')
 (ROOT/'export_report.json').write_text(json.dumps(report,indent=2))
 fig.subplots_adjust(0,0,1,1)
 fig.savefig(ROOT/'SR5_ba_hinh_chieu_xem_truoc.png',dpi=160)
 plt.close(fig)
 print(path,flush=True)

if __name__=='__main__':main()
