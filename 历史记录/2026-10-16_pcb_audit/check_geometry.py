import json, math, pathlib, collections, csv
ROOT = pathlib.Path(__file__).parent
docs = json.loads((ROOT/'parsed_records.json').read_text(encoding='utf-8'))
pcb = next(d for d in docs if d['head']['docType']=='PCB')
def rows(d,t): return [r for r in d['rows'] if r['h']['type']==t and r['d'] is not None]
def attrs(d,id): return {r['d']['key']:r['d']['value'] for r in rows(d,'ATTR') if r['d'].get('parentId')==id}
def rot(x,y,a):
 a=math.radians(a); return (x*math.cos(a)-y*math.sin(a),x*math.sin(a)+y*math.cos(a))
items=[]
def pad(p,id,net,ref,ox=0,oy=0,ang=0):
 if p.get('padType')=='NPTH' or not net: return
 x,y=rot(p['centerX'],p['centerY'],ang); x+=ox; y+=oy
 w,h=p['defaultPad']['width'],p['defaultPad']['height']; typ=p['defaultPad']['padType']; a=ang+p.get('padAngle',0)
 if typ=='RECT': local=[(-w/2,-h/2),(w/2,-h/2),(w/2,h/2),(-w/2,h/2)]
 elif typ=='OVAL':
  # Capsule boundary, long axis follows the larger pad dimension.
  local=[]
  for k in range(64):
   t=k*math.tau/64; rad=min(w,h)/2
   local.append((rad*math.cos(t)+(max(0,w-h)/2)*(1 if math.cos(t)>=0 else -1),rad*math.sin(t)+(max(0,h-w)/2)*(1 if math.sin(t)>=0 else -1)))
 else: local=[(w/2*math.cos(k*math.tau/64),h/2*math.sin(k*math.tau/64)) for k in range(64)]
 poly=[(x+rot(u,v,a)[0],y+rot(u,v,a)[1]) for u,v in local]
 items.append(dict(id=id,net=net,ref=ref,kind='pad',layers=[1,2] if p['layerId']==12 else [p['layerId']],poly=poly,center=(x,y)))
for c in rows(pcb,'COMPONENT'):
 a=attrs(pcb,c['h']['id']); fp=next(d for d in docs if d['head']['docType']=='FOOTPRINT' and d['head']['uuid']==a['Footprint'])
 nets={json.loads(r['h']['id'])[3]:r['d']['padNet'] for r in rows(pcb,'PAD_NET') if json.loads(r['h']['id'])[1]==c['h']['id']}
 for p in rows(fp,'PAD'): pad(p['d'],c['h']['id']+'/'+p['h']['id'],nets.get(p['h']['id'],''),a['Designator']+'.'+p['d']['num'],c['d']['x'],c['d']['y'],c['d']['angle'])
for p in rows(pcb,'PAD'): pad(p['d'],p['h']['id'],p['d']['netName'],'EXT:'+p['d']['netName'])
for r in rows(pcb,'LINE'):
 p=r['d']; items.append(dict(id=r['h']['id'],net=p['netName'],ref=r['h']['id'],kind='line',layers=[p['layerId']],seg=[(p['startX'],p['startY']),(p['endX'],p['endY'])],radius=p['width']/2))
for p in items:
 pts=p.get('poly',p.get('seg')); radius=p.get('radius',0); p['box']=[min(v[0] for v in pts)-radius,min(v[1] for v in pts)-radius,max(v[0] for v in pts)+radius,max(v[1] for v in pts)+radius]
def pseg(p,a,b):
 dx,dy=b[0]-a[0],b[1]-a[1]; t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy))) if dx*dx+dy*dy else 0
 return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
def cross(a,b,c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
def segdist(a,b,c,d):
 if cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0: return 0
 return min(pseg(a,c,d),pseg(b,c,d),pseg(c,a,b),pseg(d,a,b))
def edges(p): return list(zip(p,p[1:]+p[:1]))
def inside(p,poly):
 s=[cross(a,b,p) for a,b in edges(poly)]; return min(s)>=-1e-8 or max(s)<=1e-8
def gap(a,b):
 if a['kind']==b['kind']=='line': return segdist(*a['seg'],*b['seg'])-a['radius']-b['radius']
 if a['kind']=='line' or b['kind']=='line':
  l,p=(a,b) if a['kind']=='line' else (b,a)
  if any(inside(v,p['poly']) for v in l['seg']): return -l['radius']
  return min(segdist(*l['seg'],u,v) for u,v in edges(p['poly']))-l['radius']
 if inside(a['poly'][0],b['poly']) or inside(b['poly'][0],a['poly']): return -1
 return min(segdist(u,v,s,t) for u,v in edges(a['poly']) for s,t in edges(b['poly']))
parent=list(range(len(items)))
def find(i):
 while parent[i]!=i: parent[i]=parent[parent[i]]; i=parent[i]
 return i
shorts=[]; clear=[]
for i,a in enumerate(items):
 for j in range(i):
  b=items[j]
  if not set(a['layers'])&set(b['layers']): continue
  ba,bb=a['box'],b['box']; lim=6
  if ba[0]>bb[2]+lim or bb[0]>ba[2]+lim or ba[1]>bb[3]+lim or bb[1]>ba[3]+lim: continue
  g=gap(a,b)
  if a['net']==b['net']:
   if g<=0.15: parent[find(i)]=find(j)
  elif g<5.9843:
   issue=dict(a=a['ref'],a_net=a['net'],b=b['ref'],b_net=b['net'],gap_mil=round(g,4),a_id=a['id'],b_id=b['id'],layers=list(set(a['layers'])&set(b['layers'])))
   (shorts if g<-.1 else clear).append(issue)
nets=collections.defaultdict(list)
for i,p in enumerate(items): nets[p['net']].append(i)
connect=[]
for n,ids in nets.items():
 pads=[i for i in ids if items[i]['kind']=='pad']
 if len(pads)<2:continue
 groups=collections.defaultdict(list)
 for i in pads: groups[find(i)].append(items[i]['ref'])
 connect.append(dict(net=n,pads=len(pads),groups=list(groups.values()),connected=len(groups)==1))
result=dict(scope='Explicit copper tracks and pad shapes only; no poured copper, module internal wiring, vias or manufacturer ERC/DRC engine. 64 point ellipse approximation; 0.15 mil contact tolerance.',units='mil; multiply by 0.0254 for mm',items=len(items),pads=sum(p['kind']=='pad' for p in items),tracks=sum(p['kind']=='line' for p in items),shorts=shorts,clearance_under_5_9843mil=clear,connectivity=connect,missing_limit_pads=[n for n in ['PG3','PG4'] if len([p for p in items if p['kind']=='pad' and p['net']==n])<2])
(ROOT/'geometry_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
(ROOT/'copper_items.json').write_text(json.dumps(items,ensure_ascii=False),encoding='utf-8')
print(json.dumps(dict(items=result['items'],pads=result['pads'],tracks=result['tracks'],shorts=shorts,clearance_count=len(clear),disconnected=[c for c in connect if not c['connected']]),ensure_ascii=False,indent=2))
