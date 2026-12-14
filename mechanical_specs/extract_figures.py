"""Extract four manufacturer drawings as vector PDF; no dimension redrawing."""
import fitz,json,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent
src=ROOT/'sources/ROKAE_SR5_Hardware_Installation_Manual_EN.pdf'
doc=fitz.open(src)
clips={'workspace':(29,(.255,.180,.710,.690)), 'transport':(36,(.282,.355,.725,.651)),
       'base_mount':(37,(.258,.285,.915,.500)), 'tool_flange':(39,(.257,.105,.847,.365))}
record={}
for name,(idx,box) in clips.items():
    p=doc[idx];r=fitz.Rect(box[0]*p.rect.width,box[1]*p.rect.height,box[2]*p.rect.width,box[3]*p.rect.height)
    out=fitz.open();pg=out.new_page(width=r.width,height=r.height);pg.show_pdf_page(pg.rect,doc,idx,clip=r)
    out.save(ROOT/f'figures/{name}.pdf');out[0].get_pixmap(matrix=fitz.Matrix(3,3)).save(ROOT/f'figures/{name}.png')
    record[name]={'pdf_page_1_based':idx+1,'printed_page':idx-3,'clip_pdf_points':list(r)}
record['manual_sha256']=hashlib.sha256(src.read_bytes()).hexdigest()
(ROOT/'figure_sources.json').write_text(json.dumps(record,indent=2)+'\n')
print(record)
