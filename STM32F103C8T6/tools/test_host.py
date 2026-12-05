from pathlib import Path
import re, subprocess, sys
root=Path(__file__).resolve().parents[1]
out=root/'Output/host_tests';out.mkdir(parents=True,exist_ok=True)
gcc=sys.argv[1] if len(sys.argv)>1 else 'D:/Sofwarwe/Tool/ClionWithSTM32/STM32/MinGW/bin/gcc.exe'
s=(root/'Core/Src/controller.c').read_text('utf-8')
s=re.sub(r'^#include "[^\n]+"\n','',s,flags=re.M)
s=s.replace('0x0800FC00U','((uintptr_t)flash_memory)')
(out/'controller_under_test.c').write_text(s,'utf-8')
exe=out/'test_controller.exe'
subprocess.run([gcc,'-std=c99','-Wall','-Wextra','-Werror','-I',str(root/'Core/Inc'),'-I',str(out),str(root/'tests/test_controller.c'),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
