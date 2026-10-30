from pathlib import Path
import subprocess, json, hashlib, re
ROOT = Path(__file__).resolve().parents[2]
PROJ = ROOT / "Workspace_电子系统设计/Followline"
RUN = Path(__file__).resolve().parent
GCC = Path("D:\\STM32CubeIDE_1.19.0\\STM32CubeIDE\\plugins\\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344\\tools\\bin\\arm-none-eabi-gcc.exe")
entries = (PROJ / 'Debug/objects.list').read_text().splitlines()
objects = [line.strip().strip('"').removeprefix('./') for line in entries if line.strip()]
objects = [obj for obj in objects if obj != 'Core/Src/adc.o']
build = RUN / 'build'
build.mkdir(exist_ok=True)
flags = ['-mcpu=cortex-m4','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-mthumb']
incs = ['Core/Inc','Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/STM32F4xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Device/ST/STM32F4xx/Include','Drivers/CMSIS/Include']
log=[]
for obj in objects:
    src = obj[:-2] + ('.s' if '/Startup/' in obj else '.c')
    target = build / obj
    target.parent.mkdir(parents=True,exist_ok=True)
    out = target.relative_to(ROOT).as_posix()
    out = '../../' + out
    args = [str(GCC),src,*flags,'-g3','-DDEBUG','-DUSE_HAL_DRIVER','-DSTM32F407xx','-c',*['-I'+x for x in incs],'-O0','-ffunction-sections','-fdata-sections','-Wall','--specs=nano.specs','-o',out]
    if src.endswith('.c'): args.insert(2,'-std=gnu11')
    else: args[1:1]=['-x','assembler-with-cpp']
    p=subprocess.run(args,cwd=PROJ,capture_output=True,text=True,encoding='utf-8',errors='replace')
    log.append(src+': exit='+str(p.returncode)+'\n'+p.stdout+p.stderr)
    if p.returncode:
        (RUN/'build.log').write_text('\n'.join(log),encoding='utf-8')
        raise SystemExit(p.returncode)
elf='../../'+(build/'Followline_no_battery_adc.elf').relative_to(ROOT).as_posix()
mapfile=elf.removesuffix('.elf')+'.map'
objargs=['../../'+(build/obj).relative_to(ROOT).as_posix() for obj in objects]
args=[str(GCC),'-o',elf,*objargs,*flags,'-TSTM32F407ZGTX_FLASH.ld','--specs=nosys.specs','-Wl,-Map='+mapfile,'-Wl,--gc-sections','-static','--specs=nano.specs','-Wl,--start-group','-lc','-lm','-Wl,--end-group']
p=subprocess.run(args,cwd=PROJ,capture_output=True,text=True,encoding='utf-8',errors='replace')
log.append('LINK exit='+str(p.returncode)+'\n'+p.stdout+p.stderr)
text='\n'.join(log)
(RUN/'build.log').write_text(text,encoding='utf-8')
result={'compiled_source_files':len(objects),'link_exit':p.returncode,'build_warnings':len(re.findall(r'warning:',text)),'flashed':False}
if p.returncode==0:result['new_elf_sha256']=hashlib.sha256((build/'Followline_no_battery_adc.elf').read_bytes()).hexdigest()
(RUN/'build-result.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result))
raise SystemExit(p.returncode)
