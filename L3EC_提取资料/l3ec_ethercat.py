# -*- coding: utf-8 -*-
"""
雷赛 L3EC 伺服驱动器 EtherCAT Python 调试命令
================================================
协议: EtherCAT CoE + CiA 402 (DSP402), 从站 ESI 文件: L3EC_V1.02.xml
依赖: pysoem (SOEM 封装), Windows 需安装 Npcap (勾选 "WinPcap API-compatible Mode")

接线:
  电脑网卡(静态IP,如 192.168.1.100) --RJ45--> 驱动器 CN3 (EtherCAT IN)
  驱动器 CN4 (OUT) 空置或接下一台从站
  (调试参数也可通过 Type-C 口用 Motion Studio 2 软件, 与本脚本无关)

用法示例:
  python l3ec_ethercat.py scan                 # 枚举网卡并扫描从站
  python l3ec_ethercat.py info                 # 读从站身份/编码器分辨率
  python l3ec_ethercat.py enable               # CiA402 使能
  python l3ec_ethercat.py disable              # 断使能(自由停车)
  python l3ec_ethercat.py status               # 读状态字/位置/速度/错误码
  python l3ec_ethercat.py mode 8               # 设操作模式(8=CSP 循环同步位置)
  python l3ec_ethercat.py pp --pos 262144 --speed 50000 --acc 200000 --dec 200000 --wait
  python l3ec_ethercat.py jog --dist 26214 --speed 30000        # PP 相对运动
  python l3ec_ethercat.py home --method 35 --offset 500     # 设零点: 当前位置记为原点(可选偏移)
  python l3ec_ethercat.py home --fast 30000 --slow 5000     # 撞限位回机械原点(HM)
  python l3ec_ethercat.py csp --pos 0 --speed 0 --cycle 0.002   # 循环同步位置(PDO)
  python l3ec_ethercat.py feed --units-per-rev 500              # 电子齿轮: 每转指令脉冲数
  python l3ec_ethercat.py --limits -1000,1000 pp --pos 500 --speed 30000 --wait  # 带软限位运动
  python l3ec_ethercat.py abs --enable    # 开启绝对值(多圈断电记忆), 断电重启生效
  python l3ec_ethercat.py abs --clear     # 多圈清零+复位报警(先机械归零+断使能)
  python l3ec_ethercat.py abs             # 查看当前绝对值编码器模式 P00.15
  python l3ec_ethercat.py limit            # 查看当前软限位
  python l3ec_ethercat.py limit --min -1000 --max 1000   # 单独设置软限位(Pre-OP下)

位置单位: 指令单位 (command unit). M3 电机 18 位绝对值编码器 = 262144 P/r.
  电子齿轮: 每转指令脉冲数 6092-01h = N 时, 1 指令单位 = 编码器分辨率/N 转
  例: 滑轨丝杆导程 5mm/转, 想 1 指令单位=0.01mm → 每转 500 指令单位 → feed 500

软限位 607Dh (CiA 402): 607D-01h=下限 607D-02h=上限, PP绝对/CSP模式下驱动器强制拦截.
  须在 Pre-OP 状态设置, 断电不保存(每次上电需重设). 相对运动(jog)由本脚本主站侧校验.
  解决断电丢失: 编辑同目录 l3ec_config.json 的 limits 字段(如 [-10000, 10000]),
  之后每次运行命令自动重设软限位; 命令行 --limits 优先级更高.
"""

import argparse
import json
import os
import struct
import sys
import time

import pysoem

# ---------------- CiA 402 常量 ----------------
CW_DISABLE = 0x0000          # 断使能(自由停车)
CW_SHUTDOWN = 0x0006         # 关闭主电 → Ready to switch on
CW_SWITCH_ON = 0x0007        # Switch on → Switched on
CW_ENABLE_OP = 0x000F        # Enable operation → Operation enabled
CW_FAULT_RESET = 0x0080      # 故障复位(上升沿)

MODE_PP = 1                  # 协议位置模式(非同步, 推荐)
MODE_PV = 3
MODE_PT = 4
MODE_HM = 6
MODE_CSP = 8                 # 循环同步位置模式(同步, 需 DC + PDO)
MODE_CSV = 9
MODE_CST = 10

# 状态字位掩码 (CiA 402)
STATUS_READY = 0x21          # 0,1 位 = Ready to switch on
STATUS_SWITCHED = 0x23       # 0,1,2 位 = Switched on
STATUS_OP = 0x27             # 0,1,2,3 位 = Operation enabled
STATUS_MASK = 0x6F
STATUS_FAULT = 0x08          # 第 3 位 = Fault
STATUS_TARGET_REACHED = 0x0400   # 第 10 位 = 目标到达 (PP)
STATUS_SETPT_ACK = 0x1000        # 第 12 位 = 新位置应答(PP) / 原点完成(HM)


# ---------------- 小工具 ----------------
def rd_u16(slave, idx, sub=0):
    return struct.unpack('<H', slave.sdo_read(idx, sub))[0]

def rd_u32(slave, idx, sub=0):
    return struct.unpack('<I', slave.sdo_read(idx, sub))[0]

def rd_s32(slave, idx, sub=0):
    return struct.unpack('<i', slave.sdo_read(idx, sub))[0]

def rd_s8(slave, idx, sub=0):
    return struct.unpack('<b', slave.sdo_read(idx, sub))[0]

def wr_u16(slave, idx, val, sub=0):
    slave.sdo_write(idx, sub, struct.pack('<H', val))

def wr_u32(slave, idx, val, sub=0):
    slave.sdo_write(idx, sub, struct.pack('<I', val))

def wr_s32(slave, idx, val, sub=0):
    slave.sdo_write(idx, sub, struct.pack('<i', val))

def wr_s8(slave, idx, val, sub=0):
    slave.sdo_write(idx, sub, struct.pack('<b', val))


# ---------------- 连接与状态机 ----------------
def connect(adapter=None):
    """打开网卡, 扫描从站并做 PDO 映射配置."""
    if adapter is None:
        adapters = pysoem.find_adapters()
        if not adapters:
            sys.exit('未找到可用网卡(需安装 Npcap 且启用网卡)')
        for i, a in enumerate(adapters):
            print(f'  [{i}] {a.name}  {a.desc}')
        # 自动挑有线以太网卡(EtherCAT 不能用 WiFi/虚拟/WAN 网卡)
        wired = [a for a in adapters
                 if not any(k in a.desc.lower() for k in (b'wifi', b'wi-fi', b'wireless', b'bluetooth',
                                                          b'virtual', b'wan', b'loopback'))
                 and any(k in a.desc.lower() for k in (b'realtek', b'intel', b'ethernet', b'pcie',
                                                       b'gbe', b'gigabit'))]
        chosen = wired[0] if wired else adapters[0]
        adapter = chosen.name
        print(f'自动选择网卡: {adapter}  {chosen.desc}')
    master = pysoem.Master()
    master.open(adapter)
    if master.config_init() <= 0:
        master.close()
        sys.exit('未发现 EtherCAT 从站, 请检查 RJ45 接线与从站供电')
    slave = master.slaves[0]
    print(f'从站: {slave.name}  VID=0x{slave.man:04X} PID=0x{slave.id:04X} Rev=0x{slave.rev:04X}')
    master.config_map()
    return master, slave


def _wait_status(slave, want, mask=STATUS_MASK, timeout=5.0):
    """轮询状态字直到与 want 匹配(默认屏蔽无关位)."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        sw = rd_u16(slave, 0x6041)
        if (sw & mask) == want:
            return sw
        time.sleep(0.01)
    raise TimeoutError(f'状态字超时: 当前 0x{sw:04X}, 期望 0x{want:04X}')


def drive_enable(slave, timeout=5.0):
    """CiA402 状态机: 故障复位 → 0x06 → 0x07 → 0x0F."""
    sw = rd_u16(slave, 0x6041)
    if sw & STATUS_FAULT:
        print('检测到故障, 执行复位 0x80')
        wr_u16(slave, 0x6040, CW_FAULT_RESET)
        time.sleep(0.1)
        wr_u16(slave, 0x6040, CW_DISABLE)
        _wait_status(slave, STATUS_READY, timeout=timeout)
    if (sw & STATUS_MASK) == STATUS_OP:
        print('已处于 Operation enabled')
        return
    wr_u16(slave, 0x6040, CW_SHUTDOWN)
    _wait_status(slave, STATUS_READY, timeout=timeout)
    wr_u16(slave, 0x6040, CW_SWITCH_ON)
    _wait_status(slave, STATUS_SWITCHED, timeout=timeout)
    wr_u16(slave, 0x6040, CW_ENABLE_OP)
    _wait_status(slave, STATUS_OP, timeout=timeout)
    print('使能完成: Operation enabled')


def drive_disable(slave):
    wr_u16(slave, 0x6040, CW_DISABLE)
    print('已断使能(自由停车)')


def set_mode(slave, mode):
    """写操作模式 6060h 并确认 6061h."""
    wr_s8(slave, 0x6060, mode)
    for _ in range(100):
        if rd_s8(slave, 0x6061) == mode:
            print(f'操作模式已切换: {mode}')
            return
        time.sleep(0.02)
    raise TimeoutError(f'操作模式切换失败: 6061h={rd_s8(slave, 0x6061)}')


# ---------------- 软限位 (607Dh) ----------------
DEFAULT_LIMIT_LO = -2**31
DEFAULT_LIMIT_HI = 2**31 - 1
CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'l3ec_config.json')


def load_config_limits():
    """读取 l3ec_config.json 中的软限位配置(断电不保存的补偿方案). 无配置返回 None."""
    try:
        with open(CONFIG_FILE, encoding='utf-8') as f:
            cfg = json.load(f)
        limits = cfg.get('limits')
        if limits and len(limits) == 2:
            return int(limits[0]), int(limits[1])
    except FileNotFoundError:
        pass
    except (ValueError, KeyError, TypeError) as e:
        print(f'警告: 配置文件 {CONFIG_FILE} 解析失败({e}), 忽略', file=sys.stderr)
    return None


def set_limits(master, slave, lo, hi):
    """设置软限位 607D-01h/02h. 手册要求: 必须在 Pre-OP 状态, 断电不保存."""
    if lo >= hi:
        sys.exit(f'错误: 下限 {lo} 必须小于上限 {hi}')
    master.state = pysoem.PREOP_STATE
    master.write_state()
    if master.state_check(pysoem.PREOP_STATE, timeout=50000) != pysoem.PREOP_STATE:
        raise RuntimeError('进入 Pre-Operational 失败(写软限位需 Pre-OP 状态)')
    wr_s32(slave, 0x607D, lo, sub=1)
    wr_s32(slave, 0x607D, hi, sub=2)
    print(f'软限位已设置: [{lo}, {hi}] 指令单位 (断电不保存, 下次上电需重设)')


def check_limits(slave, target):
    """主站侧软限位校验. 未设置(默认全范围)时放行; 越界抛错."""
    lo = rd_s32(slave, 0x607D, 1)
    hi = rd_s32(slave, 0x607D, 2)
    if lo == DEFAULT_LIMIT_LO and hi == DEFAULT_LIMIT_HI:
        return  # 未设置软限位
    if not (lo <= target <= hi):
        raise RuntimeError(f'目标位置 {target} 超出软限位 [{lo}, {hi}]')


def read_status(slave):
    sw = rd_u16(slave, 0x6041)
    err = rd_u16(slave, 0x603F)
    pos = rd_s32(slave, 0x6064)
    vel = rd_s32(slave, 0x606C)
    mode = rd_s8(slave, 0x6061)
    print(f'状态字 0x{sw:04X} | 错误码 0x{err:04X} | 模式 {mode} | '
          f'实际位置 {pos} | 速度 {vel}')
    if sw & STATUS_FAULT:
        print('!! 故障状态')
    return sw


# ---------------- 协议位置模式 (PP, 非同步) ----------------
def pp_move(slave, pos, speed, acc=0, dec=0, relative=False, wait=False, timeout=30.0):
    """
    协议位置模式绝对/相对运动.
    6040h bit6: 0=绝对 1=相对; bit4: 0→1 触发新位置点.
    """
    drive_enable(slave)
    set_mode(slave, MODE_PP)
    # 主站侧软限位校验(双保险, 驱动器侧也会拦)
    if relative:
        check_limits(slave, rd_s32(slave, 0x6064) + pos)
    else:
        check_limits(slave, pos)
    wr_u32(slave, 0x6081, speed)                 # 最大速度 指令单位/s
    if acc:
        wr_s32(slave, 0x6083, acc)               # 加速度 指令单位/s²
    if dec:
        wr_s32(slave, 0x6084, dec)               # 减速度 指令单位/s²
    wr_s32(slave, 0x607A, pos)                   # 目标位置(相对时表示增量)

    base = CW_ENABLE_OP | (0x40 if relative else 0x00)
    wr_u16(slave, 0x6040, base)
    wr_u16(slave, 0x6040, base | 0x10)           # bit4=1 触发
    # 等待新位置点应答(状态字 bit12=1), 然后撤销 bit4
    deadline = time.time() + 5.0
    while time.time() < deadline:
        if rd_u16(slave, 0x6041) & STATUS_SETPT_ACK:
            break
        time.sleep(0.01)
    wr_u16(slave, 0x6040, base)                  # bit4=0 应答, 允许下一次运动

    if wait:
        print('等待运动完成...')
        deadline = time.time() + timeout
        while time.time() < deadline:
            sw = rd_u16(slave, 0x6041)
            if sw & STATUS_FAULT:
                raise RuntimeError(f'运动过程中报警, 错误码 0x{rd_u16(slave, 0x603F):04X}')
            if sw & STATUS_TARGET_REACHED:
                print('目标位置到达')
                return
            time.sleep(0.01)
        raise TimeoutError('运动超时未到达')
    print(f'已下发运动命令: {"相对" if relative else "绝对"}位置 {pos}, 速度 {speed}')


# ---------------- 原点模式 (HM) ----------------
def home_start(slave, fast=0, slow=0, acc=0, offset=0, method=35):
    """
    启动回原点(HM 模式). L3EC 支持除方法 36 外的所有回原点方式.
    方法 35/37 = 以当前位置为原点(设零点), 电机不旋转, 无需速度参数.
    完成后状态字 bit12 = 1, 实际位置 6064h 变为 0(或原点偏移值).
    """
    drive_enable(slave)
    set_mode(slave, MODE_HM)
    wr_s8(slave, 0x6098, method)                 # 原点方法
    if fast and slow:
        wr_u32(slave, 0x6099, fast, sub=1)       # 原点速度(快)
        wr_u32(slave, 0x6099, slow, sub=2)       # 原点速度(慢)
        if acc:
            wr_u32(slave, 0x609A, acc)           # 原点加减速度
    wr_s32(slave, 0x607C, offset)                # 原点偏移(可把零点偏到别的物理位置)
    wr_u16(slave, 0x6040, CW_ENABLE_OP | 0x10)   # bit4 0→1 原点运动开始
    if method in (35, 37):
        print(f'设零点: 当前位置已记为原点, 偏移 {offset} 指令单位')
    else:
        print(f'回原点已启动: method={method} fast={fast} slow={slow}')
    print('等待状态字 bit12=1 表示完成(可用 status 命令查看)')


# ---------------- 循环同步位置模式 (CSP, 同步, 走 PDO) ----------------
# 默认 RXPDO1(1600h): 6040h(2B) + 607Ah(4B) + 60B8h(2B) = 8B
# 默认 TXPDO1(1A00h): 603Fh(2)+6041h(2)+6061h(1)+6064h(4)+60B9h(2)+60BAh(4)+60FDh(4) = 19B
RX_CW_OFF, RX_POS_OFF = 0, 2
TX_ERR_OFF, TX_SW_OFF, TX_MODE_OFF, TX_POS_OFF = 0, 2, 4, 5


def csp_run_ex(master, slave, pos, cycle=0.002, seconds=5.0):
    """CSP 循环同步位置(PDO 方式), 供有 DC 同步的 OP 状态使用."""
    drive_enable(slave)
    set_mode(slave, MODE_CSP)

    out = bytearray(len(slave.output))
    if len(out) < RX_POS_OFF + 4:
        raise RuntimeError('RXPDO1 未映射 607Ah, 请检查从站 EEPROM PDO 配置')

    def set_target(p):
        struct.pack_into('<H', out, RX_CW_OFF, CW_ENABLE_OP)
        struct.pack_into('<i', out, RX_POS_OFF, p)
        slave.output = bytes(out)
        master.send_processdata()

    print(f'CSP 运行 {seconds}s, 周期 {cycle*1000:.0f}ms, 目标位置 {pos}')
    t0 = time.time()
    while time.time() - t0 < seconds:
        set_target(pos)
        master.receive_processdata(timeout=2000)
        if len(slave.input) >= TX_POS_OFF + 4:
            act = struct.unpack_from('<i', slave.input, TX_POS_OFF)[0]
            print(f'  目标 {pos} 实际 {act} 偏差 {act - pos}')
        time.sleep(cycle)
    # 停止: 目标位置设回当前实际位置
    act = struct.unpack_from('<i', slave.input, TX_POS_OFF)[0] if len(slave.input) >= TX_POS_OFF + 4 else pos
    set_target(act)


# ---------------- 电子齿轮 ----------------
def set_feed(slave, units_per_rev):
    """
    设置每转指令脉冲数 6092-01h.
    注意: 6092-01h 与编码器分辨率 608Fh 不相等时, 电子齿轮比 = 608Fh/6092-01h,
    此参数需在 Pre-OP 状态(未使能/未运行)设置, 断电重启生效.
    """
    res = rd_u32(slave, 0x608F, sub=1)
    print(f'编码器分辨率 608F-01h = {res} P/r')
    if units_per_rev == res:
        print('提示: 与编码器分辨率相等, 此时应改用 6091-01h/6091-02h 齿轮比')
    wr_u32(slave, 0x6092, units_per_rev, sub=1)
    print(f'已写 6092-01h = {units_per_rev} (断电重启生效)')
    print(f'即 1 指令单位 = 1/{units_per_rev} 转; 位置换算由主站负责')


# ---------------- 绝对值编码器 (P00.15 / 2015h) ----------------
def abs_show(slave):
    """读取 P00.15 绝对值编码器设置(2015h)."""
    v = rd_u32(slave, 0x2015)
    names = {0: '0=增量模式(无断电记忆)', 1: '1=多圈线性(断电记忆)',
             2: '2=多圈旋转(断电记忆)', 3: '3=单圈绝对值'}
    print(f'P00.15(2015h) = {v}  ->  {names.get(v, "其他值(5=清报警 9=多圈清零)")}')


def abs_write(slave, value):
    """写 P00.15. 1=开绝对值(断电重启生效), 9=多圈清零+复位报警(需断使能+机械归零后)."""
    wr_u32(slave, 0x2015, value)
    print(f'已写 P00.15 = {value}')
    if value == 1:
        print('已开启多圈绝对值(断电记忆), 断电重启后生效')
    elif value == 9:
        print('已执行多圈位置清零+复位报警 (机械必须先回到原点且断使能)')


# ---------------- 主流程 ----------------
def build_parser():
    p = argparse.ArgumentParser(description='雷赛 L3EC 伺服 EtherCAT 调试 (pysoem)')
    p.add_argument('--adapter', help='网卡名(默认自动选择第一个)')
    p.add_argument('--limits', default=None,
                   help='执行前设置软限位 "min,max" 指令单位, 如 "-1000,1000"')
    sub = p.add_subparsers(dest='cmd', required=True)

    sub.add_parser('scan')
    sub.add_parser('info')
    sub.add_parser('enable')
    sub.add_parser('disable')
    sub.add_parser('status')

    m = sub.add_parser('limit')
    m.add_argument('--min', type=int, default=None, help='负方向下限(需同时给 --max)')
    m.add_argument('--max', type=int, default=None, help='正方向上限(需同时给 --min)')

    m = sub.add_parser('mode'); m.add_argument('mode', type=int, help='1=PP 3=PV 4=PT 6=HM 8=CSP 9=CSV 10=CST')

    m = sub.add_parser('pp')
    m.add_argument('--pos', type=int, required=True, help='目标位置(指令单位)')
    m.add_argument('--speed', type=int, required=True, help='最大速度 指令单位/s')
    m.add_argument('--acc', type=int, default=0, help='加速度 指令单位/s²')
    m.add_argument('--dec', type=int, default=0, help='减速度 指令单位/s²')
    m.add_argument('--relative', action='store_true', help='相对运动')
    m.add_argument('--wait', action='store_true', help='等待运动完成')

    m = sub.add_parser('jog')  # 相对点动
    m.add_argument('--dist', type=int, required=True, help='点动距离(指令单位, 可负)')
    m.add_argument('--speed', type=int, required=True, help='速度')
    m.add_argument('--wait', action='store_true')

    m = sub.add_parser('home')
    m.add_argument('--fast', type=int, default=0, help='原点速度(快), 方法35/37无需')
    m.add_argument('--slow', type=int, default=0, help='原点速度(慢), 方法35/37无需')
    m.add_argument('--acc', type=int, default=0)
    m.add_argument('--offset', type=int, default=0, help='原点偏移')
    m.add_argument('--method', type=int, default=35)

    m = sub.add_parser('csp')
    m.add_argument('--pos', type=int, default=0)
    m.add_argument('--cycle', type=float, default=0.002)
    m.add_argument('--seconds', type=float, default=5.0)

    m = sub.add_parser('feed')
    m.add_argument('--units-per-rev', type=int, required=True, help='每转指令脉冲数')

    m = sub.add_parser('abs')
    g = m.add_mutually_exclusive_group()
    g.add_argument('--enable', action='store_true', help='开启绝对值 P00.15=1(断电记忆, 断电重启生效)')
    g.add_argument('--clear', action='store_true', help='多圈清零+复位报警 P00.15=9(先机械归零+断使能)')
    g.add_argument('--value', type=int, help='直接写 P00.15 原始值(0/1/2/3/5/9)')
    return p


def main():
    args = build_parser().parse_args()
    master = slave = None
    try:
        if args.cmd == 'scan':
            adapters = pysoem.find_adapters()
            if not adapters:
                sys.exit('未找到可用网卡(需安装 Npcap)')
            for i, a in enumerate(adapters):
                print(f'[{i}] {a.name}  {a.desc}')
            return

        master, slave = connect(args.adapter)

        if args.limits:  # 执行任何命令前先设置软限位(命令行优先)
            try:
                lo_s, hi_s = args.limits.split(',')
                set_limits(master, slave, int(lo_s.strip()), int(hi_s.strip()))
            except ValueError:
                sys.exit('--limits 格式应为 "min,max", 如 "-1000,1000"')
        else:  # 否则自动读取配置文件 l3ec_config.json (解决 607Dh 断电不保存)
            cfg_limits = load_config_limits()
            if cfg_limits:
                print(f'从配置文件自动设置软限位: {cfg_limits}')
                set_limits(master, slave, *cfg_limits)

        if args.cmd == 'info':
            print(f'设备名 1008h: {slave.sdo_read(0x1008, 0).decode().rstrip(chr(0))}')
            print(f'厂商 1018-01h: 0x{rd_u32(slave, 0x1018, 1):08X}')
            print(f'产品 1018-02h: 0x{rd_u32(slave, 0x1018, 2):08X}')
            print(f'编码器分辨率 608F-01h: {rd_u32(slave, 0x608F, 1)} P/r')
            print(f'每转指令脉冲 6092-01h: {rd_u32(slave, 0x6092, 1)}')
            print(f'支持模式 6502h: 0x{rd_u32(slave, 0x6502):08X}')

        elif args.cmd == 'enable':
            drive_enable(slave)
        elif args.cmd == 'disable':
            drive_disable(slave)
        elif args.cmd == 'status':
            read_status(slave)
        elif args.cmd == 'mode':
            set_mode(slave, args.mode)
        elif args.cmd == 'limit':
            if args.min is None and args.max is None:
                lo = rd_s32(slave, 0x607D, 1)
                hi = rd_s32(slave, 0x607D, 2)
                if lo == DEFAULT_LIMIT_LO and hi == DEFAULT_LIMIT_HI:
                    print(f'软限位未设置 (当前全范围 [{lo}, {hi}])')
                else:
                    print(f'当前软限位: [{lo}, {hi}] 指令单位')
            else:
                if args.min is None or args.max is None:
                    sys.exit('设置软限位需同时给出 --min 和 --max')
                set_limits(master, slave, args.min, args.max)
        elif args.cmd == 'pp':
            pp_move(slave, args.pos, args.speed, args.acc, args.dec, args.relative, args.wait)
        elif args.cmd == 'jog':
            pp_move(slave, args.dist, args.speed, relative=True, wait=args.wait)
        elif args.cmd == 'home':
            home_start(slave, args.fast, args.slow, args.acc, args.offset, args.method)
        elif args.cmd == 'csp':
            # 同步模式需要 DC 配置, 演示用 OP 状态 + PDO 循环
            master.config_dc()
            slave.dc_sync(act=True, sync0_cycle_time=int(args.cycle * 1e9))
            master.state = pysoem.SAFEOP_STATE
            master.write_state()
            if master.state_check(pysoem.SAFEOP_STATE, timeout=50000) != pysoem.SAFEOP_STATE:
                sys.exit('进入 SafeOP 失败')
            master.state = pysoem.OP_STATE
            master.write_state()
            if master.state_check(pysoem.OP_STATE, timeout=50000) != pysoem.OP_STATE:
                sys.exit('进入 OP 失败')
            csp_run_ex(master, slave, args.pos, args.cycle, args.seconds)
            master.state = pysoem.INIT_STATE
            master.write_state()
        elif args.cmd == 'feed':
            set_feed(slave, args.units_per_rev)
        elif args.cmd == 'abs':
            if args.enable:
                abs_write(slave, 1)
            elif args.clear:
                abs_write(slave, 9)
            elif args.value is not None:
                abs_write(slave, args.value)
            else:
                abs_show(slave)
    except KeyboardInterrupt:
        print('用户中断')
    except Exception as e:
        print(f'错误: {e}', file=sys.stderr)
    finally:
        if master is not None:
            try:
                master.close()
            except Exception:
                pass


if __name__ == '__main__':
    main()
