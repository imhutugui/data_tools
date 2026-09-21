"""扫描 C/C++ 源码中所有 OpenMP worksharing 指令的循环索引类型。

用途：MSVC 的 OpenMP 实现要求 worksharing `for` 的索引必须是有符号整型
（否则报 C3016），而 GCC/Clang 允许 size_t 等无符号类型。
迁到多平台构建时，用它一次性找出所有需要改为有符号的循环，
避免一轮轮编译去撞 C3016。

用法：在工程根目录执行 python tools/scan_omp.py
"""
import io, os, re

roots = ['src', 'thirdparty/pmc', 'thirdparty/robin', 'thirdparty/kiss_matcher',
         'thirdparty/small_gicp', 'thirdparty/xenium', 'thirdparty/nanoflann']
exts = ('.c', '.cc', '.cpp', '.cxx', '.h', '.hpp')
UNSIGNED = ('size_t', 'unsigned', 'vid_t', 'eid_t', 'std::size_t', 'unsigned int')

bad = []
tot = 0
for root in roots:
    for dp, _, fns in os.walk(root):
        for fn in fns:
            if not fn.endswith(exts):
                continue
            fp = os.path.join(dp, fn)
            try:
                lines = io.open(fp, encoding='utf-8', errors='replace').read().splitlines()
            except Exception:
                continue
            for i, l in enumerate(lines):
                if not re.search(r'#\s*pragma\s+omp\s+(for|parallel\s+for)\b', l):
                    continue
                tot += 1
                j = i + 1
                while j < len(lines):
                    t = lines[j].strip()
                    if t == '' or t.startswith('//'):
                        j += 1
                        continue
                    if lines[j - 1].rstrip().endswith(chr(92)):
                        j += 1
                        continue
                    break
                if j >= len(lines):
                    continue
                ln = lines[j]
                m = re.search(r'\bfor\s*\(\s*([A-Za-z_:][\w:]*)\s', ln)
                ty = m.group(1) if m else '?'
                if ty in UNSIGNED or ty.startswith('uint'):
                    bad.append((fp, j + 1, ty, ln.strip()))

print('worksharing omp 指令总数:', tot)
print('--- 仍为无符号索引的 ---')
for b in bad:
    print('%s:%d [%s] %s' % b)
if not bad:
    print('(无)')
