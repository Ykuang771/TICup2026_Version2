"""Analytical sweeps and an isolated test of the real camera frame builder.
No MCU firmware, SPICE power-stage model, or physical device is executed.
"""
import ast,csv,json,math,pathlib,struct,hashlib
R=pathlib.Path(__file__).parent
B=R.parent.parent
def save(name,rows):
 with (R/name).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
docs=json.loads((R/'parsed_records.json').read_text(encoding='utf8'))
pcb=next(d for d in docs if d['head']['docType']=='PCB')
traces=[r['d'] for r in pcb['rows'] if r['h']['type']=='LINE' and r['d']]
loss=[]
for n in ['AO1','AO2','BO1','BO2']:
 ts=[t for t in traces if t['netName']==n]
 length=sum(math.hypot(t['endX']-t['startX'],t['endY']-t['startY']) for t in ts)*.0254
 resistance=sum(1.724e-8*(math.hypot(t['endX']-t['startX'],t['endY']-t['startY'])*.0254/1000)/((t['width']*.0254/1000)*35e-6) for t in ts)
 for current in [.36,.5,1,1.2,2,3.2]:loss.append(dict(net=n,length_mm=round(length,2),width_mm=round(min(t['width'] for t in ts)*.0254,4),assumed_copper_um=35,assumed_temperature_C=20,current_A=current,resistance_ohm=round(resistance,5),drop_V=round(current*resistance,4),heat_W=round(current*current*resistance,4)))
save('motor_trace_sweep.csv',loss)
buck=[dict(input_V=vin,target_V=12,ideal_required_duty=round(12/vin,4),possible_even_in_ideal_buck=vin>=12) for vin in [12.6,12.3,12.0,11.7,11.1,10.8,10.5,9.9,9.0]]
save('buck_feasibility.csv',buck)
rc=[dict(pullup_ohm=r,bus_capacitance_pF=c,rise_30_to_70_ns=round(.8473*r*c/1000,1),within_standard_mode_1000ns=.8473*r*c/1000<=1000,low_current_at_VOL_0_4_mA=round((3.3-.4)/r*1000,3)) for r in [2200,3300,4700,10000] for c in [50,100,200,400]]
save('i2c_rc_sweep.csv',rc)
# Execute only two pure functions from the actual camera file; no imports or device setup.
camera=B/'MaixVision'/'main.py';tree=ast.parse(camera.read_text(encoding='utf8'))
functions=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ['clamp_int','build_ball_i2c_frame']]
env=dict(struct=struct,I2C_FRAME_HEAD=b'\xaa\x55',I2C_FRAME_SIZE=13)
exec(compile(ast.Module(body=functions,type_ignores=[]),str(camera),'exec'),env)
def receiver(f):
 if len(f)!=13 or f[:2]!=b'\xaa\x55' or f[2]>1 or f[7]>100:return None
 checksum=0
 for b in f[:12]:checksum^=b
 if checksum!=f[12]:return None
 def signed(lo,hi):
  v=lo|(hi<<8);return v-65536 if v&32768 else v
 return [f[2],signed(f[3],f[4]),signed(f[5],f[6]),f[7],f[8]|f[9]<<8|f[10]<<16|f[11]<<24]
cases=[]
for valid in [False,True]:
 for position in [-12.5,-5,0,5,12.5]:
  for velocity in [-50,0,50]:
   for timestamp in [0,123456,0xffffffff,0x100000001]:
    f=env['build_ball_i2c_frame'](valid,position,velocity,.8,timestamp)
    expected=[int(valid),round(position*100) if valid else 0,round(velocity*10) if valid else 0,80 if valid else 0,timestamp&0xffffffff]
    assert receiver(f)==expected,(f,receiver(f),expected)
    cases.append(dict(valid=valid,position_cm=position,velocity_pixel_s=velocity,timestamp=timestamp,frame_hex=f.hex(' '),passed=True))
sample=env['build_ball_i2c_frame'](True,5,-50,.8,123456)
rejected=0
for i in range(13):
 for bit in range(8):
  bad=bytearray(sample);bad[i]^=1<<bit;assert receiver(bad) is None;rejected+=1
save('vision_frame_cases.csv',cases)
pins=json.loads((R/'pin_net_table.json').read_text(encoding='utf8'))
save('pin_net_table.csv',[{k:p.get(k,'') for k in ['ref','num','pin','net']} for p in pins if p['num']])
summary=dict(scope='Analytical parameter sweeps, not SPICE, thermal simulation, or hardware validation. Frame builder is real isolated camera code; receiver is a Python translation of current C parsing rules, not executed C firmware.',frame_valid_cases=len(cases),single_bit_corruptions_rejected=rejected,motor_trace_1_2A=[x for x in loss if x['current_A']==1.2],i2c_4700ohm=[x for x in rc if x['pullup_ohm']==4700],buck_ideal=buck,track_copper_assumption_um=35,camera_sha256=hashlib.sha256(camera.read_bytes()).hexdigest())
(R/'simulation_results.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(summary,ensure_ascii=False,indent=2))
