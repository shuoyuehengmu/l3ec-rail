# -*- coding: utf-8 -*-
"""
临时验证脚本 v4: DC 同步 + ESC 看门狗调大 + 官方使能序列 + 退出回 INIT
================================================================
针对"每次指令后都出 Er81B"的根治(依据均来自手册/ESI/协议):
  1) Er81B 根因: 脚本退出时从站残留 OP 无人喂狗 -> ESC 看门狗超时.
     => 本脚本 try/finally 保证退出时把从站带回 INIT.
  2) ESC 看门狗时间: 用 pysoem 1.1.13 的 set_watchdog('pdi'/'processdata', ms)
     直接调大到 100ms, Windows 上 busy-wait 抖动不再触发 Er81B.
  3) 从站为 DC 同步设计(手册: 同步周期 250us~10ms), free-run 下控制字不生效:
     => config_dc() + dc_sync(True, 1ms) 启用 DC, Sync0 = 1ms.
  4) 官方使能序列(手册 8.4.9): cw=0 等 0x250 -> cw=6 等 0x231 -> cw=7 等 0x233
     -> cw=15 等 0x237. (掩码含 bit4 电压/bit5 快速停止/bit9 远程)
  5) HM 方法35(当前位置记 0): cw=0x1F 触发, 等状态字 bit10+bit12.
流程: config_map -> config_dc + dc_sync -> PREOP 写参数/看门狗 -> SAFEOP -> OP
      -> 复位(如故障) -> 官方使能 -> HM35 -> 断使能 -> finally 回 INIT.
"""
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


CYCLE = 0.001  # 1ms: 与 Sync0 周期一致
SYNC0_NS = 1_000_000  # DC Sync0 = 1ms
# TXPDO1 偏移: 603Fh@0 6041h@2 6061h@4 6064h@5 60B9h@9 60BAh@11 60FDh@15
TX_ERR, TX_SW, TX_POS = 0, 2, 5

m = pysoem.Master()
m.open(pick_adapter())
if m.config_init() <= 0:
    sys.exit('未发现 EtherCAT 从站')
s = m.slaves[0]
print(f'从站: {s.name}')
m.config_map()

# ---- DC 同步(从站为 DC 设计, free-run 下控制字不生效) ----
try:
    m.config_dc()
    s.dc_sync(True, sync0_cycle_time=SYNC0_NS)
    print('DC: config_dc + dc_sync(Sync0=1ms) 完成')
except Exception as e:
    print(f'DC FAIL: {e}')

# ---- 进入 PREOP ----
m.state = pysoem.PREOP_STATE
m.write_state()
if m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
    sys.exit('进入 PREOP 失败')

# ---- 调大 ESC 看门狗(治本 Er81B) + 屏蔽应用层看门狗计数 ----
try:
    print('ESC 最大看门狗时间:', s.get_max_watchdog_time(), 'ms')
    s.set_watchdog('pdi', 100)
    s.set_watchdog('processdata', 100)
    print('set_watchdog: pdi/processdata = 100ms')
except Exception as e:
    print(f'set_watchdog FAIL: {e}')
for idx, sub, val, desc in [
    (0x5004, 0x09, 0,    'Sync0漂移看门狗 屏蔽'),
    (0x5004, 0x0B, 0,    'SM2看门狗限定值 屏蔽'),
    (0x5004, 0x0D, 0,    '应用SM2/Sync0看门狗 屏蔽'),
    (0x5010, 0x00, 1000, 'PDO看门狗超时 1000ms'),
]:
    try:
        s.sdo_write(idx, sub, struct.pack('<H', val))
        print(f'OK  {idx:04X}-{sub:02X}h = {val}  {desc}')
    except Exception as e:
        print(f'FAIL {idx:04X}-{sub:02X}h: {e}')

# ---- SDO 写设零点参数 ----
s.sdo_write(0x6060, 0, struct.pack('<b', 6))    # 操作模式 = HM(6)
s.sdo_write(0x6098, 0, struct.pack('<b', 35))   # 原点方法 35: 当前位置为原点
s.sdo_write(0x607C, 0, struct.pack('<i', 0))    # 原点偏移 0
print('参数已写: 模式6(HM) 方法35 偏移0')

out = bytearray(len(s.output))
_last = [0.0]


def tick():
    """1ms busy-wait 周期发 PDO, 返回 WKC."""
    now = time.perf_counter()
    dt = now - _last[0]
    if dt < CYCLE:
        while time.perf_counter() - now < CYCLE - dt:
            pass
    _last[0] = time.perf_counter()
    s.output = bytes(out)
    m.send_processdata()
    return m.receive_processdata(timeout=0)


def set_cw(v):
    struct.pack_into('<H', out, 0, v)
    return tick()


def pdo_sw():
    return struct.unpack_from('<H', s.input, TX_SW)[0]


def pdo_err():
    return struct.unpack_from('<H', s.input, TX_ERR)[0]


def pdo_pos():
    return struct.unpack_from('<i', s.input, TX_POS)[0]


def sw():
    """状态字: 优先 TXPDO, 读到 0 才 SDO 兜底(故障态 PDO 停刷新)."""
    v = pdo_sw()
    return v if v else struct.unpack('<H', s.sdo_read(0x6041, 0))[0]


def err():
    v = pdo_err()
    return v if v else struct.unpack('<H', s.sdo_read(0x603F, 0))[0]


def wait_sw(mask, val, timeout=5.0):
    """持续 1ms 喂狗 + PDO 读状态, 直到 (sw&mask)==val."""
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        tick()
        if (sw() & mask) == val:
            return sw()
    raise RuntimeError(f'等待 (6041&{mask:02X})=={val:02X} 超时, 当前 6041={sw():04X} 603F={err():04X}')


def cw_step(cw, mask, val, label):
    set_cw(cw)
    wait_sw(mask, val)
    print(f'{label}: cw={cw:02X} -> 6041={sw():04X} 位置={pdo_pos()}')


def ok():
    return (sw() & 0x08) == 0 and err() == 0


try:
    # ---- 进入 SAFEOP -> OP ----
    for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
        m.state = st
        m.write_state()
        if m.state_check(st, timeout=50000) != st:
            sys.exit(f'进入 {st} 失败')
    print('已进入 OP')

    # 持续喂狗, 读当前状态
    for _ in range(20):
        tick()
    print(f'进OP: 6041={sw():04X} 603F={err():04X} 位置={pdo_pos()}')

    # ---- 故障复位(0->0x80->0 上升沿, 全程喂狗) ----
    if not ok():
        print(f'检测到故障 603F={err():04X}, 执行复位...')
        set_cw(0x00); [tick() for _ in range(5)]
        set_cw(0x80); [tick() for _ in range(5)]
        set_cw(0x00); [tick() for _ in range(5)]
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 5.0:
            tick()
            if ok():
                break
        print(f'复位后 6041={sw():04X} 603F={err():04X}')

    # ---- 官方使能序列(手册 8.4.9) ----
    cw_step(0x00, 0x250, 0x250, '初始态')      # 控制字0, 等电压/快速停止/远程
    cw_step(0x06, 0x231, 0x231, 'Shutdown')     # -> Ready to switch on
    cw_step(0x07, 0x233, 0x233, 'Switch on')    # -> Switched on
    cw_step(0x0F, 0x237, 0x237, 'Enable op')    # -> Operation enabled
    print(f'已使能, 位置={pdo_pos()}')

    # ---- HM35: 当前位置记为 0 ----
    set_cw(0x1F)  # 0x0F | bit4 触发原点运动
    print('已触发设零点(HM35, 当前位置记0)...')
    done = False
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 10:
        tick()
        w = sw()
        if (w & 0x1000) and (w & 0x0400):  # bit12 原点完成 + bit10 位置到达
            done = True
            break
    print(f'设零点完成={done} 6041={sw():04X} 位置 6064h={pdo_pos()}')

    # ---- 断使能 ----
    set_cw(0x00); [tick() for _ in range(10)]
    print(f'已断使能 6041={sw():04X} 位置={pdo_pos()}')
    print('==== 完成 ====')
finally:
    # ---- 保底: 回 INIT, 防止从站残留 OP 无人喂狗触发 Er81B ----
    try:
        set_cw(0x00)
        m.state = pysoem.INIT_STATE
        m.write_state()
        m.state_check(pysoem.INIT_STATE, timeout=20000)
        print('已回 INIT')
    except Exception as e:
        print(f'回 INIT 失败: {e}')
    try:
        m.close()
    except Exception:
        pass
