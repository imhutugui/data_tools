"""解析 PE 可执行文件的导入表，列出非系统 DLL 依赖。

用途：在 Windows 上验证依赖形态与 OpenMP 是否真的生效。
  - 出现 VCOMP140.DLL ⇒ MSVC 的 /openmp 确实生效（否则只会静默退成单线程）。
  - 出现 tbb12.dll 等⇒该依赖是动态库，发布时需随 exe 一同携带。
用法：python tools/pe_imports.py [exe路径]（默认 build/windows/x64/release/standalone_odometry.exe）
不依赖 dumpbin（后者常不在 PATH 上）。
"""
import struct, sys

def read_imports(path):
    data = open(path, 'rb').read()
    if data[:2] != b'MZ':
        return None, 'not PE'
    pe = struct.unpack_from('<I', data, 0x3C)[0]
    if data[pe:pe+4] != b'PE\0\0':
        return None, 'bad PE sig'
    coff = pe + 4
    machine, nsec, _, _, _, optsize, _ = struct.unpack_from('<HHIIIHH', data, coff)
    opt = coff + 20
    magic = struct.unpack_from('<H', data, opt)[0]
    pe32plus = (magic == 0x20b)
    # data directories start
    dd = opt + (112 if pe32plus else 96)
    # import table = entry 1
    imp_rva, imp_size = struct.unpack_from('<II', data, dd + 8)
    # section table
    secs = []
    so = opt + optsize
    for i in range(nsec):
        name, vsize, vaddr, rawsize, rawptr = struct.unpack_from('<8sIIII', data, so + i*40)
        secs.append((vaddr, vsize, rawptr, rawsize))
    def rva2off(rva):
        for vaddr, vsize, rawptr, rawsize in secs:
            if vaddr <= rva < vaddr + max(vsize, rawsize):
                return rawptr + (rva - vaddr)
        return None
    names = []
    off = rva2off(imp_rva)
    if off is None:
        return [], 'no import dir'
    while True:
        entry = data[off:off+20]
        if len(entry) < 20 or entry == b'\0'*20:
            break
        orig, tstamp, fwd, name_rva, first_thunk = struct.unpack('<IIIII', entry)
        no = rva2off(name_rva)
        if no is None:
            break
        end = data.index(b'\0', no)
        names.append(data[no:end].decode('ascii', 'replace'))
        off += 20
        if len(names) > 300:
            break
    return names, ('PE32+' if pe32plus else 'PE32'), machine

p = sys.argv[1] if len(sys.argv) > 1 \
    else r'build\windows\x64\release\standalone_odometry.exe'
print('目标:', p)
res = read_imports(p)
if res[0] is None:
    print('解析失败:', res[1])
else:
    names, arch, machine = res
    print('架构:', arch, 'machine=0x%04x' % machine)
    print('导入 DLL 共 %d 个:' % len(names))
    sysdll = ('api-ms-win-', 'kernel32', 'user32', 'advapi32', 'msvcrt',
              'ucrtbase', 'vcruntime', 'shell32', 'ole32', 'oleaut32',
              'ws2_32', 'crypt32', 'bcrypt', 'gdi32', 'comdlg32', 'shlwapi',
              'psapi', 'version', 'ntdll', 'dbghelp', 'imm32', 'winmm',
              'secur32', 'userenv', 'iphlpapi', 'dwmapi', 'uxtheme', 'mpr',
              'netapi32', 'comctl32', 'msimg32', 'wtsapi32', 'setupapi',
              'rpcrt4', 'opengl32', 'normaliz')
    third = []
    for n in names:
        low = n.lower()
        base = low.split('\\')[-1]
        stem = base.split('.')[0]
        if any(low.startswith(s) or stem == s for s in sysdll):
            continue
        third.append(n)
    print('--- 非系统 DLL ---')
    for n in third:
        print('  ', n)
    if not third:
        print('   (无)')
