"""Geometry screening and parameterized lumped coupling sweeps, NOT field solving.
Coupling values are swept assumptions rather than extracted PCB parasitics.
"""
import json,csv,math,pathlib,collections
R=pathlib.Path(__file__).parent
docs=json.loads((R/'parsed_records.json').read_text(encoding='utf8'))
pcb=next(d for d in docs if d['head']['docType']=='PCB')
tr=[dict(r['d'],id=r['h']['id']) for r in pcb['rows'] if r['h']['type']=='LINE' and r['d']]
power={'AO1','AO2','BO1','BO2'}
pwm={'PE9','PE11','PE6','PF1','PB8','PF4','PF5','PF6'}
victims={'PA0','PA1','PB4','PB5','PB6','PB7','PC6','PG5','PF0','PF1','PF3','PB8','PB9','PG0','PG1'}
def pair(a,b):
 ax,ay=a['endX']-a['startX'],a['endY']-a['startY'];bx,by=b['endX']-b['startX'],b['endY']-b['startY']
 la,lb=math.hypot(ax,ay),math.hypot(bx,by)
 if la<1e-9 or lb<1e-9 or abs(ax*by-ay*bx)/(la*lb)>0.001:return None
 ux,uy=ax/la,ay/la;dx,dy=b['startX']-a['startX'],b['startY']-a['startY']
 t0=dx*ux+dy*uy;t1=t0+bx*ux+by*uy;lo=max(0,min(t0,t1));hi=min(la,max(t0,t1))
 overlap=max(0,hi-lo)*.0254
 distance=abs(dx*uy-dy*ux)*.0254
 edge=distance-(a['width']+b['width'])*.0254/2
 if overlap<2:return None
 return dict(aggressor=a['netName'],victim=b['netName'],same_layer=a['layerId']==b['layerId'],aggressor_layer=a['layerId'],victim_layer=b['layerId'],overlap_mm=round(overlap,3),center_separation_mm=round(distance,4),lateral_edge_gap_mm=round(edge,4),start_x_mm=round((a['startX']+ux*lo)*.0254,3),start_y_from_top_mm=round(-(a['startY']+uy*lo)*.0254,3),end_x_mm=round((a['startX']+ux*hi)*.0254,3),end_y_from_top_mm=round(-(a['startY']+uy*hi)*.0254,3),a_id=a['id'],v_id=b['id'])
near=[]
for a in tr:
 if a['netName'] not in power|pwm:continue
 for b in tr:
  if b['netName'] not in victims or b['netName']==a['netName']:continue
  p=pair(a,b)
  if p and p['lateral_edge_gap_mm']<=3.0:near.append(p)
near.sort(key=lambda x:(not x['same_layer'],0 if x['aggressor'] in power else 1,-x['overlap_mm']))
def save(name,data):
 if not data:return
 with (R/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=data[0]);w.writeheader();w.writerows(data)
save('parallel_route_pairs.csv',near)
# A resistively held victim, shunt Cv to reference and mutual Cm to a ramping aggressor.
# (Cv+Cm)dv/dt + v/R = Cm*dVa/dt. No clamps, mutual inductance, or transmission lines.
coupling=[]
for dv in [3.3,12]:
 for r in [50,2200,4700,10000,40000,1e9]:
  for cv in [10,20,50]:
   for cm in [.2,1,2,5,10]:
    for rise in [20,100,500]:
     tau=r*(cv+cm)*1e-12
     peak=r*cm*1e-12*dv/(rise*1e-9)*(-math.expm1(-rise*1e-9/tau))
     coupling.append(dict(aggressor_step_V=dv,victim_hold_R_ohm=r,victim_C_pF=cv,assumed_coupling_C_pF=cm,edge_rise_ns=rise,calculated_peak_V=round(peak,5),decay_tau_ns=round(tau*1e9,3)))
save('capacitive_coupling_sweep.csv',coupling)
bounce=[dict(shared_L_nH=l,current_step_A=i,current_rise_ns=t,ground_shift_V=round(l*i/t,4)) for l in [1,5,10,20] for i in [.36,.72,1,3.2] for t in [20,100,1000]]
save('shared_ground_inductance_sweep.csv',bounce)
same=[p for p in near if p['same_layer']];cross=[p for p in near if not p['same_layer']]
summary=dict(scope='Screening of straight parallel segments only. No extracted Cm, no complete inductive/magnetic coupling, no cable model, no certified EMC/temperature result. Cross-layer lateral distance is not physical separation; FR4 lies between layers.',same_layer_parallel_segments=same,cross_layer_parallel_segments=cross,lumped_coupling_examples=[p for p in coupling if p['aggressor_step_V']==12 and p['victim_C_pF']==20 and p['assumed_coupling_C_pF']==1 and p['edge_rise_ns']==20],firmware_findings=['TIM2/TIM3/TIM4 input filters = 4; TIM8 ICFilter/TriggerFilter = 4','Encoder and PWM input GPIO initialization uses GPIO_NOPULL; actual external/module pullups and output impedance not given','PF3 input GPIO_NOPULL; I2C uses GPIO_NOPULL; carrier has no discrete pullups','STEP and motor PWM GPIO speed LOW; I2C GPIO speed VERY_HIGH','PG3/PG4 have internal pullups but no dedicated carrier connectors','vision_data_valid not cleared merely by missing data; no periodic application timeout observed in main.c','XOR validates a frame but two matching bit flips in different data bytes can cancel'])
(R/'robustness_results.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(dict(same_layer=same,cross_layer_top15=cross[:15],coupling_examples=summary['lumped_coupling_examples']),ensure_ascii=False,indent=2))
