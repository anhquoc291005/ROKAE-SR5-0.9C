"""Recompute the printed humanoid leg example, standard DH, dimensions in mm."""
from pathlib import Path
import numpy as np,json,hashlib
P=Path(__file__).resolve().parent
q=np.array([86.7306,0,51.6615,97.3276,-45,15]);T=np.eye(4)
for th,d,a,al in zip(np.deg2rad(q+[-90,-90,135,0,0,90]),[115,75,0,0,0,50],[0,0,150,160,60,0],np.deg2rad([90,90,0,0,90,0])):
    c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
    T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
p=np.array([15,120,300])
out={'assumption':'Standard DH, printed table page 43 and example page 52, no additional unreported base/tool transform',
     'q_deg':q.tolist(),'FK_mm':T[:3,3].tolist(),'target_mm':p.tolist(),'position_error_mm':float(np.linalg.norm(T[:3,3]-p)),'T':T.tolist()}
source=P.parents[1]/'2026-02-05_14-36-32_do_an_tkhtck___cdttm_.16.22m.pdf'
if source.exists():out['source_pdf_sha256']=hashlib.sha256(source.read_bytes()).hexdigest()
(P/'data/humanoid_example_check.json').write_text(json.dumps(out,indent=2)+'\n')
print(out['position_error_mm'])
