# -*- coding: utf-8 -*-
"""PP 模式慢速正向运动 20cm (200mm = 1.615r ≈ 13553000 指令单位, 齿轮 1转=8388608).
- 导程按实测反推 ≈ 124mm/转: 零点-16.1566r → 末端-0.0006r = 16.156r = 2m.
- 软限位 607D 从 ±10000 临时调大到 ±100000000, 避免 PP 拦截.
- 速度 0.05转/s = 约 6.2mm/s(很慢), 加速 1转/s².
- 控制字全走 SDO(OP 下已验证有效), 期间 1ms PDO 喂狗.
- 退出回 INIT 防 Er81B."""
import pysoem
import struct
import sys
import time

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


def wr(s, idx, val, sub=0, fmt='<H'):
    s.sdo_write(idx, sub, struct.pack(fmt, val))


# 导程按实测反推: 零点→末端 16.156r = 2m → 124mm/转
# 标定(三次实测合并): 13553000→201 + 26971000→402 + 26881600→401 = 67405600单位/1004mm → 67137 单位/mm
# 20cm = 200mm × 67137 = 13,427,400 单位
DIST = 13_427_400        # 20cm(三次实测合并标定 67137 单位/mm)
VEL = 419_430            # 0.05转/s (很慢; 124mm导程≈6.2mm/s)
ACC = 8_388_608          # 1转/s²
MOVE_TIMEOUT = 120       # 1.615r@0.05转/s = 32s, 留足余量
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

m.state = pysoem.PREOP_STATE
m.write_state()
if m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
    sys.exit('进 PREOP 失败')
# 检查残留报警(如上次的 Er81B), 尝试故障复位
f = rd(s, 0x603F)
if f:
    print(f'!! 检测到残留报警 603F={f:04X}, 尝试故障复位...')
    try:
        wr(s, 0x6040, 0x0000)
        time.sleep(0.1)
        wr(s, 0x6040, 0x0080)  # fault reset 上升沿
        time.sleep(0.5)
        wr(s, 0x6040, 0x0000)
        time.sleep(0.2)
    except Exception as e:
        print(f'复位失败: {e}')
    print(f'复位后 603F={rd(s,0x603F):04X}')
else:
    print('603F=0 无残留报警')
try:
    s.set_watchdog('pdi', 1000)
    s.set_watchdog('processdata', 1000)
    print('set_watchdog: pdi/processdata = 1000ms')
except Exception as e:
    print(f'!! set_watchdog FAIL: {e}')
for idx, sub, val in [(0x5004, 0x09, 0), (0x5004, 0x0B, 0), (0x5004, 0x0D, 0), (0x5010, 0x00, 1000)]:
    try:
        s.sdo_write(idx, sub, struct.pack('<H', val))
    except Exception as e:
        print(f'!! 写 {idx:04X}-{sub:02X} FAIL: {e}')
# 临时放宽软限位(±10000 仅 0.006mm, 必拦 20cm)
wr(s, 0x607D, -100_000_000, 1, '<i')
wr(s, 0x607D, 100_000_000, 2, '<i')
print(f'软限位已放宽: {rd(s,0x607D,1,"<i")} ~ {rd(s,0x607D,2,"<i")}')
# PP 模式 + 运动参数
wr(s, 0x6060, 1, 0, '<b')
print(f'模式=PP(1), 速度={VEL} 加速度={ACC}')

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


try:
    for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
        m.state = st
        m.write_state()
        if m.state_check(st, timeout=50000) != st:
            sys.exit(f'进 {st} 失败')
    print(f'已进 OP: 6041={sw():04X} 603F={rd(s,0x603F):04X}')

    # 进 OP 后若仍有残留报警(Er81B 等), OP 下 fault reset 才有效
    f = rd(s, 0x603F)
    if f:
        print(f'!! OP 下仍有报警 603F={f:04X}, 执行 fault reset...')
        wr(s, 0x6040, 0x0000)
        wait_sw(0x250, 0x250, 3.0)
        wr(s, 0x6040, 0x0080)  # fault reset 上升沿
        time.sleep(0.5)
        wr(s, 0x6040, 0x0000)
        time.sleep(0.2)
        print(f'复位后 603F={rd(s,0x603F):04X} 6041={sw():04X}')

    # 使能
    wr(s, 0x6040, 0x0000)
    wait_sw(0x250, 0x250, 3.0)
    wr(s, 0x6040, 0x0006)
    wait_sw(0x231, 0x231, 3.0)
    wr(s, 0x6040, 0x0007)
    wait_sw(0x233, 0x233, 3.0)
    wr(s, 0x6040, 0x000F)
    if not wait_sw(0x237, 0x237, 5.0):
        sys.exit(f'使能失败 603F={rd(s,0x603F):04X}')
    print(f'已使能: 6041={sw():04X}')

    # 写速度/加减速/目标(相对增量, 正向)
    # 注意: PP 运动速度 = 6081h(协议速度); 6085h 只是急停减速度, 不是速度!
    wr(s, 0x6081, VEL, 0, '<I')       # 协议速度 (真正控制运动快慢)
    wr(s, 0x6083, ACC, 0, '<I')       # 协议加速度
    wr(s, 0x6084, ACC, 0, '<I')       # 协议减速度
    wr(s, 0x6085, ACC, 0, '<I')       # 急停减速度也调保守(急停时慢停)
    wr(s, 0x607A, DIST, 0, '<i')
    print(f'目标相对增量 607Ah = {DIST} (标定 67137 单位/mm ≈ 200mm), '
          f'速度 6081h={rd(s,0x6081,"<I")} = {VEL/8388608:.3f} 转/s, '
          f'加速度={rd(s,0x6083,"<I")} 减速度={rd(s,0x6084,"<I")} 急停减速度={rd(s,0x6085,"<I")}')

    # 触发: cw=0x5F (bit6相对 + bit4新位置点, 一次上升沿)
    wr(s, 0x6040, 0x005F)
    print(f'运动已触发: 6041={sw():04X}')

    # 等位置到达 bit10 (10转@0.05转/s ≈ 200s)
    t0 = time.perf_counter()
    last_print = [0.0]
    arrived = False
    while time.perf_counter() - t0 < MOVE_TIMEOUT:
        tick()
        w = sw()
        if w & 0x0400:
            arrived = True
            break
        if w & 0x0008 or (rd(s, 0x603F) != 0):  # 故障/错误码
            print(f'!! 异常: 6041={w:04X} 603F={rd(s,0x603F):04X}')
            break
        if time.perf_counter() - last_print[0] > 2.0:  # 每2s打印进度
            last_print[0] = time.perf_counter()
            print(f'  [{time.perf_counter()-t0:5.1f}s] 实际位置6064h={rd(s,0x6064,"<i")} '
                  f'指令位置6062h={rd(s,0x6062,"<i")} 速度反馈606Ch={rd(s,0x606C,"<i")} '
                  f'6041={w:04X}')
    print(f'位置到达={arrived} 耗时={time.perf_counter()-t0:.1f}s 6041={sw():04X} 603F={rd(s,0x603F):04X}')

    # 清触发位
    wr(s, 0x6040, 0x000F)
    time.sleep(0.2)
    # 断使能: 等回到 Ready to switch on (运动停止+断使能时从站固件较忙, 多等)
    wr(s, 0x6040, 0x0000)
    w = wait_sw(0x250, 0x250, 15.0)
    print(f'已断使能: 6041={w:04X} 603F={rd(s,0x603F):04X}')
finally:
    try:
        wr(s, 0x6040, 0x0000)
    except Exception:
        pass
    # 稳健回 INIT: 检查返回值, 失败重试; 回 INIT 成功前从站绝不能残留 OP(否则停帧必出 Er81B)
    ok_init = False
    for attempt in range(3):
        try:
            m.state = pysoem.INIT_STATE
            m.write_state()
            st = m.state_check(pysoem.INIT_STATE, timeout=5000)
            if st == pysoem.INIT_STATE:
                ok_init = True
                break
        except Exception:
            pass
        print(f'回 INIT 第{attempt+1}次未确认, 重试...')
        time.sleep(0.5)
    if ok_init:
        print('已回 INIT')
    else:
        # 兜底: 至少回到 SAFEOP(无过程数据要求), 避免停帧触发看门狗
        try:
            m.state = pysoem.SAFEOP_STATE
            m.write_state()
            m.state_check(pysoem.SAFEOP_STATE, timeout=5000)
            print('回 INIT 失败, 已兜底回 SAFEOP')
        except Exception as e:
            print(f'兜底回 SAFEOP 失败: {e}')
    m.close()
