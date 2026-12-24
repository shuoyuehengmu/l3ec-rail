# -*- coding: utf-8 -*-
"""OP 下用 SDO 写控制字驱动 402 状态机 + HM35 设零点.
前提(PREOP 已确认): 从站 603F=0 无故障, 6060=6(HM), 6098=35, 当前 6041=0x250 取消启动.
进 OP 后持续 1ms PDO 喂狗, 控制字全走 SDO (PDO 通路已验证不通, SDO 是唯一路径).
方法35: 当前位置记 0, 电机不转. 退出回 INIT 防 Er81B."""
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
        return f'ERR:{e}'


def wr(s, idx, val, sub=0, fmt='<H'):
    s.sdo_write(idx, sub, struct.pack(fmt, val))


CYCLE = 0.001
m = pysoem.Master()
m.open(pick_adapter())
if m.config_init() <= 0:
    sys.exit('未发现从站')
s = m.slaves[0]
print(f'从站: {s.name}')
m.config_map()
try:
    m.config_dc()
    s.dc_sync(True, sync0_cycle_time=1_000_000)
except Exception as e:
    print(f'DC FAIL: {e}')

# PREOP: 写参数 + 看门狗
m.state = pysoem.PREOP_STATE
m.write_state()
if m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
    sys.exit('进 PREOP 失败')
try:
    s.set_watchdog('pdi', 100)
    s.set_watchdog('processdata', 100)
    print('set_watchdog: 100ms')
except Exception as e:
    print(f'set_watchdog FAIL: {e}')
for idx, sub, val in [(0x5004, 0x09, 0), (0x5004, 0x0B, 0), (0x5004, 0x0D, 0), (0x5010, 0x00, 1000)]:
    try:
        s.sdo_write(idx, sub, struct.pack('<H', val))
    except Exception:
        pass
s.sdo_write(0x6060, 0, struct.pack('<b', 6))
s.sdo_write(0x6098, 0, struct.pack('<b', 35))
s.sdo_write(0x607C, 0, struct.pack('<i', 0))
print('参数已写: HM(6) 方法35 偏移0')

out = bytearray(len(s.output))
_last = [0.0]


def tick():
    now = time.perf_counter()
    dt = now - _last[0]
    if dt < CYCLE:
        while time.perf_counter() - now < CYCLE - dt:
            pass
    _last[0] = time.perf_counter()
    s.output = bytes(out)
    m.send_processdata()
    m.receive_processdata(timeout=0)


def sw():
    return rd(s, 0x6041)


def wait_sw(mask, val, timeout=5.0):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        tick()
        w = sw()
        if (w & mask) == val:
            return w
    return sw()


def step(cw, mask, val, label):
    wr(s, 0x6040, cw)
    w = wait_sw(mask, val)
    okk = (w & mask) == val
    print(f'{label}: cw={cw:02X} -> 6041={w:04X} {"OK" if okk else "FAIL"}')
    return okk


try:
    for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
        m.state = st
        m.write_state()
        if m.state_check(st, timeout=50000) != st:
            sys.exit(f'进 {st} 失败')
    print(f'已进 OP, 初始 6041={sw():04X} 603F={rd(s,0x603F):04X} 6040={rd(s,0x6040):04X}')

    # 官方使能序列(全 SDO)
    if not step(0x0000, 0x250, 0x250, '初始态(cw=0)'):
        # 如果已经在准备启动或以上, 先回到取消启动
        wr(s, 0x6040, 0x0000)
        wait_sw(0x250, 0x250, 3.0)
        print(f'回取消启动: 6041={sw():04X}')
    step(0x0006, 0x231, 0x231, 'Shutdown(cw=6)')
    step(0x0007, 0x233, 0x233, 'Switch on(cw=7)')
    if not step(0x000F, 0x237, 0x237, 'Enable op(cw=F)'):
        sys.exit(f'使能失败, 603F={rd(s,0x603F):04X}')
    print(f'已使能! 6064h={rd(s,0x6064,"<i")}')

    # HM35: 控制字 bit4 0->1 上升沿触发, 当前位置记 0
    wr(s, 0x6040, 0x001F)  # 0x0F -> 0x1F
    print(f'HM35 已触发, 6041={sw():04X}')
    done = False
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 10:
        tick()
        w = sw()
        if (w & 0x1000) and (w & 0x0400):
            done = True
            break
    print(f'设零点完成={done} 6041={sw():04X} '
          f'6063h={rd(s,0x6063,"<i")} 6064h={rd(s,0x6064,"<i")} 603F={rd(s,0x603F):04X}')

    # 断使能
    wr(s, 0x6040, 0x0000)
    wait_sw(0x250, 0x250, 3.0)
    print(f'已断使能, 6041={sw():04X}')
finally:
    try:
        wr(s, 0x6040, 0x0000)
    except Exception:
        pass
    try:
        m.state = pysoem.INIT_STATE
        m.write_state()
        m.state_check(pysoem.INIT_STATE, timeout=20000)
        print('已回 INIT')
    except Exception as e:
        print(f'回 INIT 失败: {e}')
    m.close()
