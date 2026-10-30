"""Read epro2 without changing it; regenerate local records and pin tables."""
import csv,json,pathlib,sys,zipfile,hashlib
R=pathlib.Path(__file__).parent
source=pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else R.parent.parent/'PCB'/'美化后.epro2'
with zipfile.ZipFile(source) as z:
 raw=z.read(next(n for n in z.namelist() if n.endswith('.epru'))).decode('utf8')
 (R/'project.epru').write_text(raw,encoding='utf8')
 preview=next((n for n in z.namelist() if n.endswith('.webp')),None)
 if preview:(R/'pcb_preview.webp').write_bytes(z.read(preview))
docs=[]
for i,line in enumerate(raw.splitlines()):
 if not line:continue
 h,v=line.split('||',1)
 if v.endswith('|'):v=v[:-1]
 r=dict(i=i,h=json.loads(h),d=json.loads(v) if v else None)
 if r['h']['type']=='DOCHEAD':docs.append(dict(head=r['d'],rows=[]))
 else:docs[-1]['rows'].append(r)
def rows(doc,t):return [r for r in doc['rows'] if r['h']['type']==t and r['d'] is not None]
def attrs(doc,id):return {r['d']['key']:r['d']['value'] for r in rows(doc,'ATTR') if r['d'].get('parentId')==id}
pcb=next(d for d in docs if d['head']['docType']=='PCB')
sch=next(d for d in docs if d['head']['docType']=='SCH_PAGE')
pins=[]
for c in rows(pcb,'COMPONENT'):
 a=attrs(pcb,c['h']['id']);ref=a['Designator']
 sc=next(r for r in rows(sch,'COMPONENT') if attrs(sch,r['h']['id']).get('Designator')==ref)
 sa=attrs(sch,sc['h']['id']);sym=next(d for d in docs if d['head']['docType']=='SYMBOL' and d['head']['uuid']==sa['Symbol'])
 names={attrs(sym,p['h']['id']).get('Pin Number'):attrs(sym,p['h']['id']).get('Pin Name') for p in rows(sym,'PIN')}
 for p in rows(pcb,'PAD_NET'):
  k=json.loads(p['h']['id'])
  if k[1]==c['h']['id']:pins.append(dict(ref=ref,num=k[2],padId=k[3],pin=names.get(k[2]),net=p['d']['padNet'],component=c['h']['id']))
(R/'parsed_records.json').write_text(json.dumps(docs,ensure_ascii=False,indent=2),encoding='utf8')
(R/'pin_net_table.json').write_text(json.dumps(pins,ensure_ascii=False,indent=2),encoding='utf8')
ext=[dict(id=p['h']['id'],net=p['d']['netName'],x_mm=round(p['d']['centerX']*.0254,3),y_from_board_top_mm=round(-p['d']['centerY']*.0254,3)) for p in rows(pcb,'PAD')]
(R/'extension_pads.json').write_text(json.dumps(ext,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(dict(source=str(source),sha256=hashlib.sha256(source.read_bytes()).hexdigest(),components=len(rows(pcb,'COMPONENT')),standalone_pads=len(ext),tracks=len(rows(pcb,'LINE'))),ensure_ascii=False))
