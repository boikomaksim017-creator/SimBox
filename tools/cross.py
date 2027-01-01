"""Linux -> portable Windows x64, using the MS ABI in GCC and the PE linker in binutils."""
from pathlib import Path
import tempfile, subprocess, sys
source=Path(__file__).resolve().parents[1]
output=Path(sys.argv[1] if len(sys.argv)>1 else 'SimBox.exe').resolve()
imports={
 'KERNEL32': 'CloseHandle FlushFileBuffers CreateEventA CreateFileA CreateFileW MoveFileExW FreeLibrary DeleteFileW CreateThread DeleteFileA ExitProcess GetModuleHandleA GetProcAddress GetSystemInfo GetTempFileNameA GetTempPathA LoadLibraryA QueryPerformanceCounter QueryPerformanceFrequency ReadFile SetEvent SetFilePointerEx Sleep WaitForSingleObject WriteFile',
 'USER32': 'CreateWindowExW DefWindowProcW DispatchMessageW GetClientRect GetDC LoadCursorA MessageBoxA PeekMessageW RegisterClassW ReleaseCapture SetCapture SetProcessDPIAware ShowWindow TranslateMessage',
 'GDI32': 'ChoosePixelFormat SetPixelFormat SwapBuffers',
 'OPENGL32':'wglCreateContext wglGetProcAddress wglMakeCurrent',
 'msvcrt': 'atan2 acos cos exp floor free malloc memcpy memset pow sin _snprintf sqrt'
}
with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
 def run(*cmd):subprocess.run(cmd,cwd=tmp,check=True)
 flags='-D_WIN32 -DSIMBOX_CROSS -fshort-wchar -mabi=ms -mno-red-zone -fno-stack-protector -fpie -fno-asynchronous-unwind-tables -fno-ident -fno-exceptions -fno-rtti -ffreestanding -fno-math-errno -ffp-contract=off -fno-unwind-tables -std=c++20 -O2'
 run('g++',*flags.split(),'-c',source/'src/main.cpp','-o','win.o')
 rel=subprocess.check_output(['readelf','-rW','win.o'],cwd=tmp,text=True)
 # GCC can keep translated menu labels and material names in read-only
 # pointer tables. Only accept absolute string pointers in those tables.
 absolute=0
 section=''
 for row in rel.splitlines():
  if row.startswith('Relocation section'):section=row.split("'")[1]
  if 'R_X86_64' not in row:continue
  kind=row.split()[2]
  if kind in ('R_X86_64_PC32','R_X86_64_PLT32'):continue
  if kind!='R_X86_64_64' or section!='.rela.data.rel.ro.local' or not row.split()[4].startswith('.rodata'):
   raise ValueError(f'Unsupported relocation in {section}: {row}')
  absolute+=1
 # Generate import libraries from Windows SDK API names. Only .a import tables are linked.
 libs=[]
 for name,symbols in imports.items():
  Path(tmp,'api.def').write_text('LIBRARY '+name+'.dll\nEXPORTS\n'+'\n'.join(symbols.split())+'\n')
  Path(tmp,'api.s').write_text('.text\n'+''.join('.global '+s+'\n'+s+': ret\n' for s in symbols.split()))
  run('as','api.s','-o','api.o')
  libs.append(name+'.a')
  run('ld','-mi386pep','--dll','api.def','api.o','--out-implib',libs[-1],'-o',name+'.dll','--entry','0')
 run('ld','-mi386pep','--subsystem','windows','--stack','0x800000,0x20000','--entry','start','--no-insert-timestamp','--strip-all','win.o',*libs,'-o',output)
 if absolute:
  pe=subprocess.check_output(['objdump','-p',output],text=True)
  if pe.count(' DIR64')!=absolute:raise ValueError('Missing PE base relocations')
 print('Built',output)
