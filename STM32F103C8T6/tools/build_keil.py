"""Compile/link the actual Keil source list, without launching or flashing a board.
Usage: python tools/build_keil.py [E:/Keil5/ARM/ARMCC/bin]
"""
from pathlib import Path
import subprocess
import sys
if hasattr(sys.stdout, 'reconfigure'): sys.stdout.reconfigure(encoding='utf-8')
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
project = root / 'MDK-ARM/Gimbal_Controller.uvprojx'
tool = Path(sys.argv[1] if len(sys.argv) > 1 else 'E:/Keil5/ARM/ARMCC/bin')
out = root / 'Output/Controller'
out.mkdir(parents=True, exist_ok=True)
tree = ET.parse(project)
target = tree.find('.//Target')
includes = target.find('.//Cads/VariousControls/IncludePath').text.split(';')
defines = target.find('.//Cads/VariousControls/Define').text.split(',')
common = ['--cpu', 'Cortex-M3', '--c99',
          '--apcs=interwork', '--no_multibyte_chars', '--split_sections', '-O2', '-g']
for item in defines:
    common += ['-D' + item.strip()]
for item in includes:
    common += ['-I', str((project.parent / item).resolve())]
log = []

def run(args):
    result = subprocess.run([str(a) for a in args], cwd=project.parent, capture_output=True)
    text = (result.stdout + result.stderr).decode('utf-8', errors='replace')
    if text:
        print(text, end='')
        log.append(text)
    (out / 'build.log').write_text('\n'.join(log), encoding='utf-8')
    if result.returncode:
        raise SystemExit(result.returncode)

objects = []
for i, entry in enumerate(target.findall('./Groups/Group/Files/File')):
    src = (project.parent / entry.findtext('FilePath')).resolve()
    if src.suffix.lower() not in ('.c', '.s'):
        continue
    obj = out / f'{i:03d}_{src.stem}.o'
    print('Compiling', src.name, flush=True)
    if src.suffix.lower() == '.s':
        run([tool / 'armasm.exe', '--cpu', 'Cortex-M3',
             '--apcs=interwork', src, '-o', obj])
    else:
        run([tool / 'armcc.exe', *common, '-c', src, '-o', obj])
    objects.append(obj)

scatter = out / 'Gimbal_Controller.sct'
scatter.write_text('''LR_IROM1 0x08000000 0x0000FC00 {
 ER_IROM1 0x08000000 0x0000FC00 {
  *.o (RESET, +First)
  *(InRoot$$Sections)
  .ANY (+RO)
 }
 RW_IRAM1 0x20000000 0x00005000 { .ANY (+RW +ZI) }
}
''', encoding='ascii')
axf = out / 'Gimbal_Controller.axf'
run([tool / 'armlink.exe', '--cpu', 'Cortex-M3',
     '--strict', '--scatter', scatter, '--entry', 'Reset_Handler', '--info',
     'summarysizes', '--summary_stderr', '--callgraph', '--map', '--list',
     out / 'Gimbal_Controller.map', '-o', axf, *objects])
run([tool / 'fromelf.exe', '--i32combined', '--output', out / 'Gimbal_Controller.hex', axf])
log.append('Build succeeded.\n')
(out / 'build.log').write_text('\n'.join(log), encoding='utf-8')
print('Build succeeded:', out / 'Gimbal_Controller.hex')
