"""Reproducible GNU ARM build, no device access. Uses locally installed toolchain."""
from pathlib import Path
import argparse,hashlib,json,os,re,subprocess,sys,time
ROOT=Path(__file__).resolve().parents[1]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--toolchain',default='D:/天问Block/twen32/tools/gcc-arm/bin');args=ap.parse_args()
    bindir=Path(args.toolchain);out=ROOT/'BuildGCC';out.mkdir(exist_ok=True)
    log=[];report={'success':False,'hardware_access':False};started=time.time()
    def run(name,args):
        p=subprocess.run([str(bindir/name),*args],cwd=ROOT,capture_output=True,text=True,errors='replace')
        log.extend([name+' '+' '.join(args),p.stdout,p.stderr])
        if p.returncode:raise RuntimeError(p.stdout+p.stderr)
        return p.stdout
    try:
        for ext in ['axf','hex','bin']:(out/('Week4_Part2.'+ext)).unlink(missing_ok=True)
        report['compiler']=run('arm-none-eabi-gcc.exe',['--version'])
        hal=['','_cortex','_rcc','_rcc_ex','_pwr','_pwr_ex','_flash','_flash_ex','_gpio','_dma','_tim','_tim_ex','_uart','_i2c','_i2c_ex']
        rtos=['tasks.c','queue.c','list.c','timers.c','event_groups.c','stream_buffer.c','portable/MemMang/heap_4.c','portable/GCC/ARM_CM4F/port.c','CMSIS_RTOS_V2/cmsis_os2.c']
        src=sorted(p.relative_to(ROOT).as_posix() for p in (ROOT/'App/Src').glob('*.c'))+['Core/system_stm32f4xx.c','Core/startup_gcc.S']+['Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal'+x+'.c' for x in hal]+['Middlewares/FreeRTOS/'+x for x in rtos]
        includes=['App/Inc','Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/CMSIS/Include','Drivers/CMSIS/Device/ST/STM32F4xx/Include','Middlewares/FreeRTOS/include','Middlewares/FreeRTOS/portable/GCC/ARM_CM4F','Middlewares/FreeRTOS/CMSIS_RTOS_V2']
        flags=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Os','-g3','-std=c99','-ffunction-sections','-fdata-sections','-fno-common','-DUSE_HAL_DRIVER','-DSTM32F446xx']
        tracked=sorted(p for folder in ['App','Core','Drivers','Middlewares','Tools'] for p in (ROOT/folder).rglob('*') if p.suffix in ['.c','.h','.s','.S','.ld','.py'] and p.is_file())
        hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
        objects=[]
        for s in src:
            obj=(out/(Path(s).stem+'.o')).relative_to(ROOT).as_posix();objects.append(obj)
            run('arm-none-eabi-gcc.exe',flags+['-I'+x for x in includes]+['-c',s,'-o',obj])
        axf='BuildGCC/Week4_Part2.axf'
        run('arm-none-eabi-gcc.exe',flags+objects+['-TCore/memory.ld','-nostartfiles','--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections,-Map=BuildGCC/Week4_Part2.map','-Wl,--start-group','-lc','-lm','-lnosys','-Wl,--end-group','-o',axf])
        for fmt,ext in [('ihex','hex'),('binary','bin')]:run('arm-none-eabi-objcopy.exe',['-O',fmt,axf,'BuildGCC/Week4_Part2.'+ext])
        report['size']=run('arm-none-eabi-size.exe',[axf]);report['inputs_sha256']=hashes
        if hashes!={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}:raise RuntimeError('Inputs changed during build')
        report['artifacts_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('Week4_Part2.*') if p.suffix in ['.axf','.bin','.hex']};report['success']=True
    except Exception as e:
        report['error']=str(e)
        for ext in ['axf','hex','bin']:(out/('Week4_Part2.'+ext)).unlink(missing_ok=True)
    report['elapsed_s']=round(time.time()-started,2)
    report['warnings']=len(re.findall(r'\bwarning:', '\n'.join(log)))
    (out/'build.log').write_text('\n'.join(log),encoding='utf-8');(out/'build_result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ['inputs_sha256','artifacts_sha256']},ensure_ascii=False,indent=2))
    return 0 if report['success'] else 1
if __name__=='__main__':sys.exit(main())
