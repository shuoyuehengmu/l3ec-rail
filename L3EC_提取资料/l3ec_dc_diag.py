# -*- coding: utf-8 -*-
"""验证 DC 同步后 PDO 是否开始刷新:
- 读 1600/1A00 映射条目(用正确格式 U8/U32)
- config_dc + dc_sync(Sync0=1ms)
- OP 下读 1C32-01/1C33-01 同步类型, 发 20 轮 PDO, 打印 input 是否刷新"""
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

# DC 同步
try:
    m.config_dc()
    s.dc_sync(True, sync0_cycle_time=1_000_000)
    print('DC: config_dc + dc_sync(Sync0=1ms) 完成')
except Exception as e:
    print(f'DC FAIL: {e}')

m.state = pysoem.PREOP_STATE
m.write_state()
if m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
    sys.exit('进 PREOP 失败')

print('\n== PREOP 下 PDO 映射(U8/U32) ==')
for idx, sub, name, fmt in [(0x1600, 0, '1600-00 条目数', '<B'),
                            (0x1600, 1, '1600-01 映射', '<I'),
                            (0x1600, 2, '1600-02 映射', '<I'),
                            (0x1600, 3, '1600-03 映射', '<I'),
                            (0x1A00, 0, '1A00-00 条目数', '<B'),
                            (0x1A00, 1, '1A00-01 映射', '<I'),
                            (0x1A00, 2, '1A00-02 映射', '<I'),
                            (0x1A00, 3, '1A00-03 映射', '<I'),
                            (0x1A00, 4, '1A00-04 映射', '<I'),
                            (0x1A00, 5, '1A00-05 映射', '<I'),
                            (0x1A00, 6, '1A00-06 映射', '<I')]:
    print(f'{name} = {rd(s, idx, sub, fmt)}')

for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
    m.state = st
    m.write_state()
    if m.state_check(st, timeout=50000) != st:
        print(f'进 {st} 失败')
        break
else:
    print('\n== OP 下 PDO 通路(DC 已配) ==')
    print(f'input 长度={len(s.input)}  output 长度={len(s.output)}')
    print('1C32-01 收同步类型 =', rd(s, 0x1C32, 1))
    print('1C33-01 发同步类型 =', rd(s, 0x1C33, 1))
    out = bytearray(len(s.output))
    struct.pack_into('<H', out, 0, 0x0000)
    for i in range(50):
        s.output = bytes(out)
        wkc = m.send_processdata()
        rc = m.receive_processdata(timeout=0)
        time.sleep(0.001)
    inp = s.input
    print(f'WKC={wkc} input前19字节: {inp[:19].hex()}')
    try:
        print(f'input解析: 603F={struct.unpack_from("<H",inp,0)[0]:04X} '
              f'6041={struct.unpack_from("<H",inp,2)[0]:04X} '
              f'6061={struct.unpack_from("<b",inp,4)[0]} '
              f'6064={struct.unpack_from("<i",inp,5)[0]}')
    except Exception as e:
        print('input解析失败:', e)
    print(f'SDO对照: 6041={rd(s,0x6041):04X} 603F={rd(s,0x603F):04X}')

try:
    m.state = pysoem.INIT_STATE
    m.write_state()
    m.state_check(pysoem.INIT_STATE, timeout=20000)
    print('已回 INIT')
except Exception as e:
    print(f'回 INIT 失败: {e}')
m.close()
