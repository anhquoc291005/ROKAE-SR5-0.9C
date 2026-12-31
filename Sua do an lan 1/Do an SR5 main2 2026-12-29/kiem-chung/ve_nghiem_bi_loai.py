# Ve Hinh 2.4 bang MuJoCo: python3 ve_nghiem_bi_loai.py egl  (hoac osmesa). Can: mujoco numpy pillow.
import os,sys
os.environ['MUJOCO_GL']=sys.argv[1]
import mujoco,json,numpy as np,re
from PIL import Image
U=os.environ.get('WELDCOM_ROOT',os.path.expanduser('~/Weldcom_2026')).rstrip('/')+'/'
x=open(U+'sr5_mujoco/generated/sr5_scene.xml').read()
x=re.sub(r'file="[^"]*/(xMateSR5_\w+\.stl)"',lambda m:'file="%sexternal/rokae_ros2/rokae_description/meshes/xMateSR5/collision/%s"'%(U,m[1]),x)
x=re.sub(r'file="[^"]*workpiece_mm.stl"','file="%ssr5_welding_demo/generated/workpiece_mm.stl"'%U,x)
x=re.sub(r'<body name="contact_probe".*?</body>','',x,flags=re.S)
x=re.sub(r'<geom name="V_seam_1".*?/>','',x);x=re.sub(r'<site name="path.*?/>','',x)
x=re.sub(r'(<geom name="V_seam_0" type="capsule" )fromto="[^"]*" size="[^"]*"',r'\1fromto="0.497925 -0.0587 0.3 0.497925 0.0587 0.3" size=".003"',x)
x=re.sub(r'name="table" type="box" pos="[^"]*" size="[^"]*" rgba="[^"]*"','name="table" type="box" pos="0.5 0 0.271" size="0.20769 0.14561 0.025" rgba=".5 .54 .6 1"',x)
x=x.replace('<geom name="floor" type="plane" size="2 2 .1" material="floor_mat" />','')
x=x.replace('offwidth="1280" offheight="800"','offwidth="1800" offheight="1800"').replace('<asset>','<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="64"/>',1)

m=mujoco.MjModel.from_xml_string(x);d=mujoco.MjData(m)
L=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'kiem_tra_8_nhanh.json')));g=lambda v:[b for b in L if abs(b['q0'][0]-v)<.02][0]
O={3:g(151.3045),5:g(-32.0596),6:g(13.5664),8:g(-166.9165),7:g(149.3269),70:dict(q0=[150.50588281770376, -126.28981865675414, -129.75169330393408, -148.05381969231843, -145.67817357551456, 93.02240088357166],startcol=['link3-ban'])}
r=mujoco.Renderer(m,1500,1500);o=mujoco.MjvOption();o.sitegroup[:]=0
m.geom('table').rgba[3]=.45
base=m.geom_rgba.copy()
def shot(n,az,el):
    m.geom_rgba[:]=base
    for c in O[n]['startcol']:
        l=c.split('-')[0];m.geom('xMateSR5_%s_visual_0'%l).rgba[:]=[.9,.25,.2,1]
    d.qpos[:6]=np.radians(O[n]['q0']);mujoco.mj_forward(m,d)
    c=mujoco.MjvCamera();c.lookat[:]=[.27,0,.30];c.distance=1.55;c.azimuth=az;c.elevation=el
    r.update_scene(d,c,o);r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0;return Image.fromarray(r.render())

from PIL import ImageChops
I=[shot(n,105,-8) for n in O]
W=Image.new('RGB',(1500,1500),'white')
b=[ImageChops.difference(i,W).getbbox() for i in I]
bx=(min(q[0] for q in b)-12,min(q[1] for q in b)-12,max(q[2] for q in b)+12,max(q[3] for q in b)+12)
w,h=bx[2]-bx[0],bx[3]-bx[1];g_=70
M=Image.new('RGB',(3*w+2*30,2*h+g_),'white')
for k,i in enumerate(I):M.paste(i.crop(bx),((k%3)*(w+30),(k//3)*(h+g_)))
print(w,h,M.size);M.save('nghiem-bi-loai.png',optimize=True)
