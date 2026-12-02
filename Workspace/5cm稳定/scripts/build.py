from pathlib import Path
import subprocess, os, json, struct, hashlib, shutil

run = Path(__file__).resolve().parent
root = run.parent
project = root / 'Followline'
debug = project / 'Debug'
if not (debug / 'makefile').is_file():
    raise SystemExit('Build the Followline Debug configuration in STM32CubeIDE first.')

out = debug / 'export'
plugins = Path(os.environ.get(
    'STM32CUBEIDE_PLUGINS', 'C:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins'
))
gcc=next(plugins.glob('*gnu-tools*/tools/bin'))
make=next(plugins.glob('*make.win32*/tools/bin/make.exe'))
env=dict(os.environ,PATH=str(gcc)+';'+str(make.parent)+';'+os.environ['PATH'])
r=subprocess.run([str(make),'-j4','all'],cwd=debug,env=env,capture_output=True)
(debug/'build.log').write_bytes(r.stdout+r.stderr)
assert r.returncode==0,(r.stdout+r.stderr).decode(errors='replace')[-6000:]
assert b'warning:' not in r.stdout+r.stderr,(r.stdout+r.stderr).decode(errors='replace')[-6000:]
elf = debug / 'Followline.elf'
out.mkdir(exist_ok=True)
for fmt,ext in [('binary','bin'),('ihex','hex')]:
    subprocess.run([str(gcc/'arm-none-eabi-objcopy.exe'),'-O',fmt,str(elf),str(out/('Followline.'+ext))],check=True)
shutil.copy2(elf,out/'Followline.elf')
symbols=subprocess.check_output([str(gcc/'arm-none-eabi-nm.exe'),'-n',str(elf)],text=True)
(debug/'symbols.txt').write_text(symbols)
a={x[2]:int(x[0],16) for line in symbols.splitlines() if len(x:=line.split())==3}
ref=json.loads((root/'calibration/horizontal_reference_active.json').read_text(encoding='utf8'))
cal=struct.pack('<8I',*ref['words']);image=(out/'Followline.bin').read_bytes()
assert image[a['horizontal_reference_record']-0x08000000:][:32]==cal
profile=struct.unpack_from('<IifffI',image,a['ball_calibration']-0x08000000)
manifest=dict(version=2026112711,sha256=hashlib.sha256(image).hexdigest(),
    calibration_offset=a['horizontal_reference_record']-0x08000000,calibration_hex=cal.hex(),
    ball_mechanical_calibration_verified=profile[0]==15,autostart=True,
    ball_calibration=dict(zip(('verified','motor_to_ball_sign','motor_deg_per_beam_deg',
                              'backlash_motor_deg','motor_limit_deg','max_step_hz'),profile)),
    installed=False,previous_board_version=2026112010,
    symbols={k:v for k,v in a.items() if k.startswith(('axis_','ball_','stepper_','absolute_','vision_'))})
(out/'firmware.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')
print('BUILD PASS, no warnings; permanent horizontal calibration preserved. Mechanical profile:',profile)
