# -*- coding: utf-8 -*-
"""只读诊断(PREOP): 读状态字/错误码/模式/位置/原点方法, 确认从站真实状态.
只进 PREOP, 全部 SDO 只读, 不写任何参数, 退出回 INIT."""
import pysoem
import struct
import sys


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
print('已进 PREOP')

for name, idx, sub, fmt in [
    ('6041h 状态字',     0x6041, 0, '<H'),
    ('603Fh 错误码',     0x603F, 0, '<H'),
    ('6060h 模式设定',   0x6060, 0, '<b'),
    ('6061h 当前模式',   0x6061, 0, '<b'),
    ('6098h 原点方法',   0x6098, 0, '<b'),
    ('607Ch 原点偏移',   0x607C, 0, '<i'),
    ('6063h 编码器位置', 0x6063, 0, '<i'),
    ('6064h 实际位置',   0x6064, 0, '<i'),
    ('6040h 控制字',     0x6040, 0, '<H'),
    ('6065h 跟随误差',   0x6065, 0, '<i'),
]:
    print(f'{name} = {rd(s, idx, sub, fmt)}')

try:
    m.state = pysoem.INIT_STATE
    m.write_state()
    m.state_check(pysoem.INIT_STATE, timeout=20000)
except Exception as e:
    print(f'回 INIT 失败: {e}')
m.close()
print('已回 INIT')
