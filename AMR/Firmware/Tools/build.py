"""Build the complete firmware with ARMCC 5.06. Never connects to a device.
Run: python Tools/build.py --keil C:/Keil_v5
Outputs remain in Week4_Part2/Build. Python standard library only.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
HAL_MODULES = ['', '_cortex', '_rcc', '_rcc_ex', '_pwr', '_pwr_ex',
               '_flash', '_flash_ex', '_gpio', '_dma', '_tim', '_tim_ex',
               '_uart', '_i2c', '_i2c_ex']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--keil', default='D:/Keil_v5')
    args = parser.parse_args()
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    bindir = Path(args.keil).resolve() / 'ARM/ARMCC/bin'
    build = ROOT / 'Build'
    build.mkdir(exist_ok=True)
    (build/'tmp').mkdir(exist_ok=True)
    environment = os.environ.copy()
    environment['TMP'] = str(build/'tmp')
    environment['TEMP'] = str(build/'tmp')
    started = time.time()
    log = []
    report = {'success': False, 'hardware_access': False}

    def run(executable, argv):
        cmd = [str(bindir / executable), *argv]
        result = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True,
                                errors='replace', check=False, env=environment)
        line = executable + ' ' + ' '.join(argv)
        log.extend([line, result.stdout])
        print(line)
        if result.stdout:
            print(result.stdout.rstrip())
        if result.returncode:
            raise RuntimeError(f'{executable}: exit {result.returncode}')
        return result.stdout

    try:
        for filename in ['Week4_Part2.axf', 'Week4_Part2.hex', 'Week4_Part2.bin']:
            artifact = (build/filename).resolve()
            if artifact.parent != build.resolve():
                raise RuntimeError('Unexpected artifact output path.')
            artifact.unlink(missing_ok=True)
        version = run('armcc.exe', ['--vsn'])
        if not re.search(r'ARM Compiler 5\.06\b', version):
            raise RuntimeError('This project requires ARM Compiler 5.06.')
        report['compiler'] = version.strip()
        app = sorted(p.relative_to(ROOT).as_posix() for p in (ROOT/'App/Src').glob('*.c'))
        if 'App/Src/main.c' not in app:
            raise RuntimeError('App/Src/main.c is missing; full firmware build refused.')
        hal = ['Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal' + m + '.c'
               for m in HAL_MODULES]
        rtos = ['Middlewares/FreeRTOS/' + p for p in ['tasks.c','queue.c','list.c','timers.c','event_groups.c','stream_buffer.c','portable/MemMang/heap_4.c','portable/RVDS/ARM_CM4F/port.c','CMSIS_RTOS_V2/cmsis_os2.c']]
        sources = app + ['Core/system_stm32f4xx.c'] + hal + rtos
        inputs = sorted({p.relative_to(ROOT).as_posix()
                         for folder in ['App', 'Core', 'Drivers', 'Middlewares']
                         for p in (ROOT/folder).rglob('*')
                         if p.is_file() and p.suffix in {'.c', '.h', '.s', '.sct'}})
        input_hashes = {p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in inputs}
        # Keep IDE source groups synchronized with the exact CLI build inputs.
        project = ROOT/'Week4_Part2.uvprojx'
        tree = ET.parse(project)
        for group in tree.findall('.//Group'):
            if group.findtext('GroupName') == 'Application':
                entries = group.find('Files')
                entries.clear()
                for source in app + rtos:
                    f = ET.SubElement(entries, 'File')
                    ET.SubElement(f, 'FileName').text = Path(source).name
                    ET.SubElement(f, 'FileType').text = '1'
                    ET.SubElement(f, 'FilePath').text = '.\\' + source.replace('/', '\\')
        for node in tree.findall('.//IncludePath'):
            if 'App' in (node.text or ''):
                node.text += ';.\\Middlewares\\FreeRTOS\\include;.\\Middlewares\\FreeRTOS\\portable\\RVDS\\ARM_CM4F;.\\Middlewares\\FreeRTOS\\CMSIS_RTOS_V2' if 'Middlewares' not in node.text else ''
        ET.indent(tree, space='  ')
        tree.write(project, encoding='utf-8', xml_declaration=True)
        flags = ['--cpu=Cortex-M4', '--fpu=FPv4-SP', '--thumb', '--c99',
                 '--library_type=microlib', '-D__MICROLIB', '-DUSE_HAL_DRIVER',
                 '-DSTM32F446xx', '-O2', '-Ospace', '-g', '--split_sections']
        includes = ['Middlewares/FreeRTOS/include', 'Middlewares/FreeRTOS/portable/RVDS/ARM_CM4F', 'Middlewares/FreeRTOS/CMSIS_RTOS_V2', 'App/Inc', 'Drivers/STM32F4xx_HAL_Driver/Inc',
                    'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
                    'Drivers/CMSIS/Include', 'Drivers/CMSIS/Device/ST/STM32F4xx/Include']
        objects = []
        for source in sources:
            obj = 'Build/' + Path(source).stem + '.o'
            if obj in objects:
                raise RuntimeError('Duplicate object basename: ' + obj)
            run('armcc.exe', flags + ['-I' + p for p in includes] + ['-c', source, '-o', obj])
            objects.append(obj)
        startup = 'Core/startup_stm32f446xx.s'
        obj = 'Build/startup_stm32f446xx.o'
        run('armasm.exe', ['--cpu=Cortex-M4', '--fpu=FPv4-SP', '--pd',
                          '__MICROLIB SETA 1', '-g', startup, '-o', obj])
        objects.append(obj)
        axf = 'Build/Week4_Part2.axf'
        run('armlink.exe', objects + ['--cpu=Cortex-M4', '--fpu=FPv4-SP',
            '--library_type=microlib', '--scatter=Core/memory.sct',
            '--entry=Reset_Handler', '--map', '--symbols', '--info=sizes',
            '--list=Build/Week4_Part2.map', '--output=' + axf])
        run('fromelf.exe', ['--i32combined', '--output=Build/Week4_Part2.hex', axf])
        run('fromelf.exe', ['--bin', '--output=Build/Week4_Part2.bin', axf])
        report['inputs_sha256'] = {p: hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in inputs}
        if input_hashes != report['inputs_sha256']:
            raise RuntimeError('Source changed during compilation; repeat the full build.')
        report['success'] = True
        report['artifacts_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in [ROOT/axf, build/'Week4_Part2.hex', build/'Week4_Part2.bin']}
    except Exception as exc:
        report['error'] = str(exc)
        for filename in ['Week4_Part2.axf', 'Week4_Part2.hex', 'Week4_Part2.bin']:
            artifact = (build/filename).resolve()
            if artifact.parent == build.resolve():
                artifact.unlink(missing_ok=True)
        log.append('BUILD FAILED: ' + str(exc))
        print(log[-1])
    finally:
        report['elapsed_seconds'] = round(time.time() - started, 3)
        report['warnings'] = len(re.findall(r'\bwarning\s*:', '\n'.join(log), re.I))
        (build/'rebuild.log').write_text('\n'.join(log), encoding='utf-8')
        (build/'build_result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print('BUILD SUCCEEDED' if report['success'] else 'BUILD FAILED')
    return 0 if report['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
