# -*- coding: utf-8 -*-
"""只读确认电子齿轮/位置/软限位: 用于计算 20cm 运动增量."""
import pysoem
import struct
import sys

sys.stdout.reconfigure(encoding='utf-8', errors='replace')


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
        return f'ERR:{e}'


m = pysoem.Master()
m.open(pick_adapter())
if m.config_init() <= 0:
    sys.exit('未发现从站')
s = m.slaves[0]
print(f'从站: {s.name}')
m.config_map()
m.state = pysoem.PREOP_STATE
m.write_state()
m.state_check(pysoem.PREOP_STATE, timeout=30000)

for name, idx, sub, fmt in [
    ('608F-01 编码器分辨率', 0x608F, 1, '<I'),
    ('6091-01 电机转数(Feed num)', 0x6091, 1, '<I'),
    ('6092-01 每转指令脉冲(Feed den)', 0x6092, 1, '<I'),
    ('6093-01 速度单位分子', 0x6093, 1, '<I'),
    ('6094-01 速度单位分母', 0x6094, 1, '<I'),
    ('6063h 位置实际值(编码器)', 0x6063, 0, '<i'),
    ('6064h 位置实际值(指令单位)', 0x6064, 0, '<i'),
    ('6065h 跟随误差窗口', 0x6065, 0, '<I'),
    ('607D-01 软限位下限', 0x607D, 1, '<i'),
    ('607D-02 软限位上限', 0x607D, 2, '<i'),
    ('6085h 轮廓速度', 0x6085, 0, '<I'),
    ('6083h 轮廓加速度', 0x6083, 0, '<I'),
    ('6084h 轮廓减速度', 0x6084, 0, '<I'),
]:
    print(f'{name} = {rd(s, idx, sub, fmt)}')

try:
    m.state = pysoem.INIT_STATE
    m.write_state()
    m.state_check(pysoem.INIT_STATE, timeout=20000)
except Exception:
    pass
m.close()
print('已回 INIT')
