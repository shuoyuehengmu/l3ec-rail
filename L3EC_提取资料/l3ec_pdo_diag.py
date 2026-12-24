# -*- coding: utf-8 -*-
"""PDO/DC 诊断: 读从站 PDO 映射(1600/1A00/1C12/1C13) + 同步参数(1C32/1C33)
+ OP 下检查 input/output 原始字节与 WKC, 判断 PDO 通路是否工作."""
import pysoem
import struct
import sys
import time


def pick_adapter():
    ads = pysoem.find_adapters()
    wired = [a for a in ads
             if not any(k in a.desc.lower() for k in (b'wifi', b'wi-fi', b'wireless', b'bluetooth',
                                                      b'virtual', b'wan', b'loopback'))
             and any(k in a.desc.lower() for k in (b'realtek', b'intel', b'ethernet', b'pcie',
                                                   b'gbe', b'gigabit'))]
    return (wired[0] if wired else ads[0]).name


def rd(s, idx, sub=0, fmt='<H'):
    try:
        return struct.unpack(fmt, s.sdo_read(idx, sub))[0]
    except Exception as e:
        return f'ERR {e}'


m = pysoem.Master()
m.open(pick_adapter())
if m.config_init() <= 0:
    sys.exit('未发现从站')
s = m.slaves[0]
print(f'从站: {s.name}')
m.config_map()

m.state = pysoem.PREOP_STATE
m.write_state()
if m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
    sys.exit('进 PREOP 失败')

print('\n== PREOP 下 SDO 读 PDO 配置 ==')
for idx, sub, name in [(0x1C12, 1, '1C12-01 收PDO对象(应=1600)'),
                       (0x1C13, 1, '1C13-01 发PDO对象(应=1A00)'),
                       (0x1600, 0, '1600-00 条目数'),
                       (0x1600, 1, '1600-01 = 6040'),
                       (0x1600, 2, '1600-02 = 607A'),
                       (0x1600, 3, '1600-03 = 60B8'),
                       (0x1A00, 0, '1A00-00 条目数'),
                       (0x1A00, 1, '1A00-01 = 603F'),
                       (0x1A00, 2, '1A00-02 = 6041'),
                       (0x1A00, 3, '1A00-03 = 6061'),
                       (0x1A00, 4, '1A00-04 = 6064'),
                       (0x1C32, 1, '1C32-01 收同步类型'),
                       (0x1C33, 1, '1C33-01 发同步类型')]:
    print(f'{name} = {rd(s, idx, sub)}')

# 进 OP 检查 PDO 数据通路
for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
    m.state = st
    m.write_state()
    if m.state_check(st, timeout=50000) != st:
        print(f'进 {st} 失败')
        break
else:
    print('\n== OP 下 PDO 通路 ==')
    out = bytearray(len(s.output))
    struct.pack_into('<H', out, 0, 0x0000)
    print(f'input 长度={len(s.input)}  output 长度={len(s.output)}')
    for i in range(20):
        s.output = bytes(out)
        wkc = m.send_processdata()
        rc = m.receive_processdata(timeout=0)
        time.sleep(0.001)
    inp = s.input
    print(f'WKC={wkc} input前20字节: {inp[:20].hex()}')
    print(f'input解析: 603F={struct.unpack_from("<H",inp,0)[0]:04X} '
          f'6041={struct.unpack_from("<H",inp,2)[0]:04X} '
          f'6064={struct.unpack_from("<i",inp,5)[0]}')
    # 同步参数
    print('1C32-32 收同步支持/激活, 1C33-20 发周期:',
          rd(s, 0x1C32, 0x32), rd(s, 0x1C33, 0x20))
    # SDO 对照真实值
    print(f'SDO对照: 6041={rd(s,0x6041):04X} 603F={rd(s,0x603F):04X} '
          f'6064={rd(s,0x6064,"<i")}')

try:
    m.state = pysoem.INIT_STATE
    m.write_state()
    m.state_check(pysoem.INIT_STATE, timeout=20000)
    print('已回 INIT')
except Exception as e:
    print(f'回 INIT 失败: {e}')
m.close()
