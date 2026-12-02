from pathlib import Path
import subprocess,os,shutil,hashlib,json
root=Path(__file__).resolve().parents[2];run=Path(__file__).parent
desktop=root/'Workspace_电子系统设计/Followline'
actual=Path('C:/Users/LHY/STM32CubeIDE/workspace_1.19.0/Followline')
assert actual.resolve()==Path('C:/Users/LHY/STM32CubeIDE/workspace_1.19.0/Followline').resolve()
assert (actual/'Core/Inc/horizontal_calibration.h').read_bytes()==(desktop/'Core/Inc/horizontal_calibration.h').read_bytes()
for name in ['Followline.elf','Followline.hex','Followline.bin','objects.list']:
    source=actual/'Debug'/name;dest=run/'before_actual/Debug'/name
    if source.exists() and not dest.exists():
        dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dest)
files=['Core/Src/main.c','Core/Src/ball_beam.c','Core/Inc/ball_beam.h','Core/Src/stepper.c','Core/Inc/stepper.h']
for f in files:shutil.copy2(desktop/f,actual/f)
mk=actual/'Debug/Core/Src/subdir.mk';s=mk.read_text()
if '../Core/Src/ball_beam.c' not in s:
    for ext in ['c','o','d']:
        prefix='../' if ext=='c' else './';old=prefix+'Core/Src/adc.'+ext+' \\'
        assert old in s
        s=s.replace(old,old+'\n'+prefix+'Core/Src/ball_beam.'+ext+' \\')
    s=s.replace('-$(RM) ','-$(RM) ./Core/Src/ball_beam.cyclo ./Core/Src/ball_beam.d ./Core/Src/ball_beam.o ./Core/Src/ball_beam.su ',1)
    mk.write_text(s)
obj=actual/'Debug/objects.list';s=obj.read_text()
if './Core/Src/ball_beam.o' not in s:obj.write_text('"./Core/Src/ball_beam.o"\n'+s)
p=Path('C:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins')
gcc=next(p.glob('*gnu-tools*/tools/bin'));make=next(p.glob('*make.win32*/tools/bin/make.exe'))
env=dict(os.environ,PATH=str(gcc)+';'+str(make.parent)+';'+os.environ['PATH'])
r=subprocess.run([str(make),'-j4','all'],cwd=actual/'Debug',env=env,capture_output=True)
(run/'actual_build.log').write_bytes(r.stdout+r.stderr)
assert r.returncode==0,(r.stdout+r.stderr).decode(errors='replace')[-4000:]
assert b'warning:' not in r.stdout+r.stderr
subprocess.run([str(gcc/'arm-none-eabi-objcopy.exe'),'-O','binary',str(actual/'Debug/Followline.elf'),str(actual/'Debug/Followline.bin')],check=True)
subprocess.run([str(gcc/'arm-none-eabi-objcopy.exe'),'-O','ihex',str(actual/'Debug/Followline.elf'),str(actual/'Debug/Followline.hex')],check=True)
out=root/'导出/小球闭环控制_2026112011'
assert (actual/'Debug/Followline.bin').read_bytes()==(out/'Followline.bin').read_bytes()
assert all((actual/f).read_bytes()==(desktop/f).read_bytes() for f in files)
m=json.loads((out/'firmware.json').read_text());m['actual_project_synced']=True
m['actual_project']=str(actual);m['actual_binary_matches']=True
(out/'firmware.json').write_text(json.dumps(m,indent=2),encoding='utf8')
print('Actual CubeIDE source synced; build passed without warnings; BIN equals desktop build. Board was NOT flashed.')
