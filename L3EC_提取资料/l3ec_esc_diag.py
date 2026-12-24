# -*- coding: utf-8 -*-
"""读 ESI 文件 Dc/SyncManager 配置 + 从站 ESC 寄存器(DC能力/AL状态码).
帮助判断 PDO 不交换的原因."""
import os
import re
import pysoem
import struct
import sys

sys.stdout.reconfigure(encoding='utf-8', errors='replace')


# ---- 1. 找 ESI 文件并打印 Dc/Sm 配置 ----
xml_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       '..', 'L3EC_xml')
esi_path = None
for root, dirs, files in os.walk(xml_dir):
    for f in files:
        if f.lower().endswith('.xml'):
            esi_path = os.path.join(root, f)
            break
    if esi_path:
        break

if esi_path:
    print(f'ESI: {esi_path}')
    try:
        with open(esi_path, 'rb') as fh:
            data = fh.read()
        text = data.decode('utf-8', errors='replace')
        # 打印 Dc 标签
        for m in re.finditer(r'<Dc[^>]*>.*?</Dc>', text, re.S):
            print('Dc 配置:', m.group(0)[:600])
        # 打印 SyncManager 相关
        for m in re.finditer(r'<Sm\b[^>]*>.*?</Sm>', text, re.S):
            print('SM:', m.group(0)[:300])
        # 打印 1C32/1C33 相关 CoE 对象(粗查)
        for m in re.finditer(r'<Index>\s*(?:0x)?1C3[23]', text):
            st = max(0, m.start() - 100)
            print('--- 1C32/33 上下文 ---')
            print(text[st:m.start() + 500][:600])
            break
    except Exception as e:
        print(f'ESI 读取失败: {e}')
else:
    print('未找到 ESI 文件')


# ---- 2. 从站 ESC 寄存器 ----
def pick_adapter():
    ads = pysoem.find_adapters()
    wired = [a for a in ads
             if not any(k in a.desc.lower() for k in (b'wifi', b'wi-fi', b'wireless', b'bluetooth',
                                                      b'virtual', b'wan', b'loopback'))
             and any(k in a.desc.lower() for k in (b'realtek', b'intel', b'ethernet', b'pcie',
                                                   b'gbe', b'gigabit'))]
    return (wired[0] if wired else ads[0]).name


m = pysoem.Master()
m.open(pick_adapter())
if m.config_init() <= 0:
    sys.exit('未发现从站')
s = m.slaves[0]
print(f'\n从站: {s.name}')
m.config_map()

# 读 ESC DC 能力寄存器 0x0130-0x0133 (DC supported)
for reg in (0x0130, 0x0131, 0x0132, 0x0133):
    try:
        v = s.esc_read(reg, 2)
        print(f'ESC 0x{reg:04X} = 0x{struct.unpack("<H", v)[0]:04X}')
    except Exception as e:
        print(f'ESC 0x{reg:04X} 读取失败: {e}')

# 进 PREOP 看 AL 状态码
m.state = pysoem.PREOP_STATE
m.write_state()
m.state_check(pysoem.PREOP_STATE, timeout=30000)
try:
    al = s.esc_read(0x0134, 2)
    print(f'PREOP AL状态码 0x0134 = 0x{struct.unpack("<H", al)[0]:04X}')
except Exception as e:
    print(f'AL状态码读取失败: {e}')

# 进 OP 看 AL 状态码 + SM2/SM3 状态
for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
    m.state = st
    m.write_state()
    if m.state_check(st, timeout=50000) != st:
        print(f'进 {st} 失败')
        break
else:
    for reg, name in [(0x0134, 'AL状态码'), (0x0130, 'DC能力'),
                      (0x0820, 'SM2 状态'), (0x0821, 'SM2 错误/看门狗'),
                      (0x0830, 'SM3 状态'), (0x0831, 'SM3 错误/看门狗')]:
        try:
            v = s.esc_read(reg, 1 if reg >= 0x0820 else 2)
            fmt = '<B' if reg >= 0x0820 else '<H'
            print(f'OP {name} 0x{reg:04X} = 0x{struct.unpack(fmt, v)[0]:02X}' if reg >= 0x0820
                  else f'OP {name} 0x{reg:04X} = 0x{struct.unpack(fmt, v)[0]:04X}')
        except Exception as e:
            print(f'OP {name} 读取失败: {e}')

try:
    m.state = pysoem.INIT_STATE
    m.write_state()
    m.state_check(pysoem.INIT_STATE, timeout=20000)
except Exception:
    pass
m.close()
