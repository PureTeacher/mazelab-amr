from pathlib import Path
import subprocess,json,hashlib,os
root=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
os.environ['TEMP']=os.environ['TMP']=str(root/'Build/tmp')
bins=Path('C:/Keil_v5/ARM/ARMCC/bin');log=[]
def run(exe,args):
 r=subprocess.run([str(bins/exe),*map(str,args)],cwd=root,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,errors='replace');log.append(r.stdout);print(r.stdout);r.check_returncode()
inc=['App/Inc','Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/CMSIS/Include','Drivers/CMSIS/Device/ST/STM32F4xx/Include']
run('armcc.exe',['--cpu=Cortex-M4','--fpu=FPv4-SP','--thumb','--c99','--library_type=microlib','-D__MICROLIB','-DUSE_HAL_DRIVER','-DSTM32F446xx','-O1','-g','--split_sections',*['-I'+s for s in inc],'-c',out/'main.c','-o',out/'main.o'])
import importlib.util
spec=importlib.util.spec_from_file_location('production_build',root/'Tools/build.py');prod=importlib.util.module_from_spec(spec);spec.loader.exec_module(prod)
names=[p.stem for p in (root/'App/Src').glob('*.c') if p.stem!='main']+['system_stm32f4xx','startup_stm32f446xx']+['stm32f4xx_hal'+m for m in prod.HAL_MODULES]
objects=[root/'Build'/(n+'.o') for n in names]
run('armlink.exe',[*objects,out/'main.o','--cpu=Cortex-M4','--fpu=FPv4-SP','--library_type=microlib','--scatter=Core/memory.sct','--entry=Reset_Handler','--map','--symbols','--list='+str(out/'commission.map'),'--output='+str(out/'commission.axf')])
run('fromelf.exe',['--i32combined','--output='+str(out/'commission.hex'),out/'commission.axf'])
(out/'build.log').write_text('\n'.join(log),encoding='utf-8')
print('COMMISSION_IMAGE_ONLY',hashlib.sha256((out/'commission.hex').read_bytes()).hexdigest())
