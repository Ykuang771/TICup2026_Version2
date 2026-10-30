"""Cached poured-copper topology check. This does not regenerate the pours."""
import json,math,pathlib,collections
R=pathlib.Path(__file__).parent
docs=json.loads((R/'parsed_records.json').read_text(encoding='utf8'))
pcb=next(d for d in docs if d['head']['docType']=='PCB')
items=json.loads((R/'copper_items.json').read_text(encoding='utf8'))
def flatten(p):
 pts=[(p[0]*10,p[1]*10)]; i=2; mode='L'
 while i<len(p):
  if isinstance(p[i],str): mode=p[i];i+=1;continue
  if mode=='L': pts.append((p[i]*10,p[i+1]*10));i+=2
  elif mode=='ARC':
   theta=math.radians(p[i]);end=(p[i+1]*10,p[i+2]*10);i+=3;start=pts[-1]
   dx,dy=end[0]-start[0],end[1]-start[1]
   if abs(theta)<1e-8:pts.append(end);continue
   h=1/(2*math.tan(theta/2));cx=(start[0]+end[0])/2-dy*h;cy=(start[1]+end[1])/2+dx*h
   a=math.atan2(start[1]-cy,start[0]-cx);rad=math.hypot(start[0]-cx,start[1]-cy);n=max(2,math.ceil(abs(math.degrees(theta))/5))
   pts.extend((cx+rad*math.cos(a+theta*k/n),cy+rad*math.sin(a+theta*k/n)) for k in range(1,n+1))
  else:raise ValueError(mode)
 return pts
def ray(p,poly):
 x,y=p;inside=False
 for a,b in zip(poly,poly[1:]+poly[:1]):
  if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:inside=not inside
 return inside
def inregion(p,r):return sum(ray(p,q) for q in r['paths'])%2==1
ground=[dict(p) for p in items if p['kind']=='pad' and p['net']=='GND']
regions=[];spokes=[]
pourmap={r['h']['id']:r['d']['layerId'] for r in pcb['rows'] if r['h']['type']=='POUR'}
for r in pcb['rows']:
 if r['h']['type']!='POURED' or not r['d']:continue
 id=json.loads(r['h']['id'])[1]
 if not any(id in k for k in pourmap):continue
 layer=next(v for k,v in pourmap.items() if id in k)
 for f in r['d']['pourFill']:
  paths=[flatten(p) for p in f['path']]
  if f['fill']:regions.append(dict(ref=f['id'],layers=[layer],paths=paths))
  else:
   for p in paths:
    for a,b in zip(p,p[1:]):spokes.append(dict(ref=f['id'],layers=[layer],seg=[a,b],radius=f['strokeWidth']*5))
allnodes=ground+spokes+regions;parent=list(range(len(allnodes)))
def find(i):
 while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
 return i
def join(i,j):parent[find(i)]=find(j)
def distance(p,a,b):
 dx,dy=b[0]-a[0],b[1]-a[1];t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy))) if dx*dx+dy*dy else 0
 return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
for i,g in enumerate(ground):
 for j,s in enumerate(spokes,len(ground)):
  if not set(g['layers'])&set(s['layers']):continue
  if min(distance(p,*s['seg']) for p in [g['center']]+g['poly'])<=s['radius']+.2:join(i,j)
 for j,r in enumerate(regions,len(ground)+len(spokes)):
  if set(g['layers'])&set(r['layers']) and any(inregion(p,r) for p in [g['center']]+g['poly']):join(i,j)
for i,s in enumerate(spokes,len(ground)):
 for j,r in enumerate(regions,len(ground)+len(spokes)):
  if not set(s['layers'])&set(r['layers']):continue
  a,b=s['seg'];dx,dy=b[0]-a[0],b[1]-a[1];l=math.hypot(dx,dy);nx,ny=(-dy/l,dx/l) if l else (0,0)
  pts=[(p[0]+s['radius']*.9*math.cos(k*math.tau/8),p[1]+s['radius']*.9*math.sin(k*math.tau/8)) for p in [a,b,((a[0]+b[0])/2,(a[1]+b[1])/2)] for k in range(8)]
  if any(inregion(p,r) for p in pts):join(i,j)
groups=collections.defaultdict(list)
for i,p in enumerate(ground):groups[find(i)].append(p['ref'])
result=dict(scope='Cached poured areas: arc tessellation <=5 degrees, even-odd holes, thermal spoke contact and through-hole pad joining. Not a regenerated pour or manufacturer DRC.',ground_pad_count=len(ground),regions=len(regions),thermal_segments=len(spokes),groups=list(groups.values()),connected=len(groups)==1)
(R/'ground_cache_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(result,ensure_ascii=False,indent=2))
