import runpy,json,sys,pathlib; p=pathlib.Path(sys.argv[1]); a=runpy.run_path(str(p/'simulate_limits.py')); f=a['env']['build_ball_i2c_frame'](True,5,-50,.8,123456); rec=a['receiver']; good=rec(f); total=0; accepted=0; ex=None
for i in range(104):
 for j in range(i):
  b=bytearray(f);b[i//8]^=1<<(i%8);b[j//8]^=1<<(j%8);total+=1;v=rec(b)
  if v is not None:
   accepted+=1
   if v[0]==1 and v[1]!=good[1] and ex is None:ex=dict(bit_positions=[j,i],original=good,received=v,corrupted_hex=b.hex(' '))
r=dict(scope='Exhaustive two-bit changes to one valid 13-byte frame. Actual camera builder, Python translation of current C validation; not executed firmware.',total_cases=total,undetected_cases=accepted,example=ex);(p/'frame_fault_injection_results.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8');print('FAULT_RESULT',json.dumps(r,ensure_ascii=False))