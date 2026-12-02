from pathlib import Path
import runpy,json,subprocess,struct,time,statistics,argparse
root=Path(__file__).resolve().parents[2];run=Path(__file__).parent
parser=argparse.ArgumentParser();parser.add_argument('--pose',default='live');args=parser.parse_args()
ns=runpy.run_path(str(root/'导出/步进电机一键运行/control_v2.py'));m,_=ns['load_firmware']()
log=run/'measurements'/time.strftime('%Y%m%d_%H%M%S');log.mkdir(parents=True,exist_ok=True)
b=ns['Board'](log);b.check_layout(m)
gcc=next(Path('C:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins').glob('*gnu-tools*/tools/bin'))
sym=subprocess.check_output([str(gcc/'arm-none-eabi-nm.exe'),'-n',str(root/'导出/步进电机一键运行/Followline.elf')],text=True)
a={v[2]:int(v[0],16) for line in sym.splitlines() if len(v:=line.split())==3}
assert all(a[n]==v for n,v in m['symbols'].items()),'ELF and deployed manifest mismatch'
names=['stepper_firmware_version','stepper_run_request','stepper_driver_enabled','absolute_record_valid','absolute_signal_valid','absolute_relative_deg','absolute_frame_count','vision_online','vision_valid','vision_quality','vision_frame_count','vision_received_tick','vision_camera_tick','vision_position_cmx100','stepper_uptime_ms']
rows=[]
for i in range(8):
 w=b.read(0x20000000,4096);row={n:w[a[n]] for n in names}
 assert row['stepper_firmware_version']==m['version']
 assert row['stepper_run_request']==row['stepper_driver_enabled']==0,'Motor is not released'
 row['motor_angle_deg']=struct.unpack('<f',struct.pack('<I',row['absolute_relative_deg']))[0]
 q=row['vision_position_cmx100'];row['ball_cm']=(q if q<0x80000000 else q-0x100000000)*.01
 rows.append(row);time.sleep(.08)
report={'pose':args.pose,'rows':rows,'angle_median_deg':statistics.median(r['motor_angle_deg'] for r in rows),'angle_span_deg':max(r['motor_angle_deg'] for r in rows)-min(r['motor_angle_deg'] for r in rows),'encoder_valid':all(r['absolute_record_valid'] and r['absolute_signal_valid'] for r in rows),'camera_live':rows[-1]['vision_frame_count']>rows[0]['vision_frame_count'],'ball_cm_last':rows[-1]['ball_cm'],'vision_valid':rows[-1]['vision_valid']}
(log/'sample.json').write_text(json.dumps(report,indent=2),encoding='utf8')
print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
