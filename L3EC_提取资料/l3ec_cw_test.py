# -*- coding: utf-8 -*-
"""控制字通路测试: 验证 SDO 写 6040h 能否驱动 402 状态机 (PREOP 下, 无 PDO/无看门狗).
步骤: 取消启动(0x250) -> 准备启动(0x231) -> 启动(0x233) -> 允许操作(0x237)
      -> 触发 HM35(0x1F) -> 等 bit10+bit12 -> 断使能.
全流程 SDO, 不产生运动(方法35 当前位置记 0), 退出回 INIT."""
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
    return struct.unpack(fmt, s.sdo_read(idx, sub))[0]


def wr(s, idx, val, sub=0, fmt='<H'):
    s.sdo_write(idx, sub, struct.pack(fmt, val))


def state_ok(s, mask, val, timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if (rd(s, 0x6041) & mask) == val:
            return True
        time.sleep(0.1)
    return False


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

print(f'初始: 6041={rd(s,0x6041):04X} 603F={rd(s,0x603F):04X} 6040={rd(s,0x6040):04X}')

try:
    # 1) 取消启动: cw=0, 等 (6041&0x250)==0x250
    wr(s, 0x6040, 0x0000)
    print(f'写 cw=0:  6041={rd(s,0x6041):04X}', end=' ')
    print('OK' if state_ok(s, 0x250, 0x250) else f'FAIL 6041={rd(s,0x6041):04X}')

    # 2) 准备启动: cw=6, 等 0x231
    wr(s, 0x6040, 0x0006)
    print(f'写 cw=6:  6041={rd(s,0x6041):04X}', end=' ')
    print('OK' if state_ok(s, 0x231, 0x231) else f'FAIL 6041={rd(s,0x6041):04X}')

    # 3) 启动: cw=7, 等 0x233
    wr(s, 0x6040, 0x0007)
    print(f'写 cw=7:  6041={rd(s,0x6041):04X}', end=' ')
    print('OK' if state_ok(s, 0x233, 0x233) else f'FAIL 6041={rd(s,0x6041):04X}')

    # 4) 允许操作: cw=15, 等 0x237
    wr(s, 0x6040, 0x000F)
    print(f'写 cw=F:  6041={rd(s,0x6041):04X}', end=' ')
    if not state_ok(s, 0x237, 0x237):
        print(f'FAIL 6041={rd(s,0x6041):04X}')
    else:
        print(f'OK 已使能, 位置 6064h={rd(s,0x6064,"<i")}')

        # 5) 触发 HM35: bit4 0->1 (0x0F -> 0x1F), 当前位置记 0, 不运动
        wr(s, 0x6040, 0x001F)
        print(f'写 cw=1F(HM35触发): 6041={rd(s,0x6041):04X}')
        done = False
        t0 = time.time()
        while time.time() - t0 < 10:
            w = rd(s, 0x6041)
            if (w & 0x1000) and (w & 0x0400):
                done = True
                break
            time.sleep(0.1)
        print(f'设零点完成={done} 6041={rd(s,0x6041):04X} '
              f'6063h={rd(s,0x6063,"<i")} 6064h={rd(s,0x6064,"<i")}')

        # 6) 断使能: cw=0
        wr(s, 0x6040, 0x0000)
        print(f'写 cw=0(断使能): 6041={rd(s,0x6041):04X}', end=' ')
        print('OK' if state_ok(s, 0x250, 0x250) else f'FAIL 6041={rd(s,0x6041):04X}')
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
