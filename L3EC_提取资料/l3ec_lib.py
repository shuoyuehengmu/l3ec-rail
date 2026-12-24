# -*- coding: utf-8 -*-
"""
雷赛 L3EC 伺服驱动器 Python 控制库 (l3ec_lib)
================================================
协议: EtherCAT CoE + CiA 402 (DSP402)
  编码器: M3 系列 18 位绝对值编码器, 分辨率 262144 P/r (608Fh)
  位置:   6064h=实际位置, 607Ah=目标位置, 6040h=控制字, 6041h=状态字
  模式:   PP=1(位置) PV=3(速度) HM=6(回原点) CSP=8(循环同步位置)
依赖:   pip install pysoem ; Windows 需装 Npcap(勾 WinPcap API-compatible Mode)
接线:   电脑网卡 --RJ45--> 驱动器 CN3(EtherCAT IN)

用法:
    from l3ec_lib import L3ECDrive

    d = L3ECDrive(limits=(-100000, 100000))   # 连接时自动重设软限位(607Dh 断电不保存)
    d.connect()
    d.enable()
    d.move_abs(50000, speed=30000, wait=True) # 绝对运动到 50000, 等到位
    d.move_rel(-1000, speed=20000, wait=True) # 相对往回 1000
    d.home()                                  # 当前位置设为 0 (HM 方法 35)
    print(d.position())                       # 读实际位置
    d.close()
"""

import os
import struct
import sys
import time

import pysoem

# ---------------- CiA 402 常量 ----------------
CW_DISABLE = 0x0000          # 断使能(自由停车)
CW_QUICK_STOP = 0x0002       # 快速停机
CW_SHUTDOWN = 0x0006         # → Ready to switch on
CW_SWITCH_ON = 0x0007        # → Switched on
CW_ENABLE_OP = 0x000F        # → Operation enabled
CW_FAULT_RESET = 0x0080      # 故障复位(上升沿)

MODE_PP, MODE_PV, MODE_PT, MODE_HM, MODE_CSP, MODE_CSV, MODE_CST = 1, 3, 4, 6, 8, 9, 10

STATUS_MASK = 0x6F
STATUS_READY = 0x21          # Ready to switch on
STATUS_SWITCHED = 0x23       # Switched on
STATUS_OP = 0x27             # Operation enabled
STATUS_FAULT = 0x08          # bit3 = 故障
STATUS_TARGET_REACHED = 0x0400  # bit10 = PP 目标到达
STATUS_SETPT_ACK = 0x1000       # bit12 = PP 新位置应答 / HM 完成

DEFAULT_LIMIT_LO, DEFAULT_LIMIT_HI = -2**31, 2**31 - 1
CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'l3ec_config.json')


class L3ECDrive:
    """L3EC 伺服驱动器封装: 连接 / 使能 / 运动 / 限位 / 零点 / 绝对值."""

    def __init__(self, adapter=None, limits=None, cycle=0.002):
        self.adapter = adapter
        self.limits = limits            # (lo, hi) 指令单位; 连接时自动写入 607Dh
        self.cycle = cycle              # CSP 周期(s)
        self.master = None
        self.slave = None
        self._mode = None

    # ---------- 连接 / 关闭 ----------
    def connect(self):
        """打开网卡, 扫描从站, 配置 PDO, 并自动重设软限位(若给定)."""
        if self.adapter is None:
            adapters = pysoem.find_adapters()
            if not adapters:
                raise RuntimeError('未找到可用网卡(需安装 Npcap 且启用网卡)')
            wired = [a for a in adapters if any(k in a.desc.lower() for k in
                     (b'realtek', b'intel', b'ethernet', b'pcie gbe', b'gigabit'))]
            self.adapter = (wired[0] if wired else adapters[0]).name
        self.master = pysoem.Master()
        self.master.open(self.adapter)
        if self.master.config_init() <= 0:
            self.close()
            raise RuntimeError('未发现 EtherCAT 从站, 请检查 RJ45 接线与从站供电')
        self.slave = self.master.slaves[0]
        self.master.config_map()
        if self.limits is not None:
            self.set_limits(*self.limits)
        return self

    def close(self):
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = self.slave = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()

    # ---------- SDO 读写 ----------
    def rd_u16(self, idx, sub=0):
        return struct.unpack('<H', self.slave.sdo_read(idx, sub))[0]

    def rd_u32(self, idx, sub=0):
        return struct.unpack('<I', self.slave.sdo_read(idx, sub))[0]

    def rd_s32(self, idx, sub=0):
        return struct.unpack('<i', self.slave.sdo_read(idx, sub))[0]

    def rd_s8(self, idx, sub=0):
        return struct.unpack('<b', self.slave.sdo_read(idx, sub))[0]

    def wr_u16(self, idx, val, sub=0):
        self.slave.sdo_write(idx, sub, struct.pack('<H', val))

    def wr_s32(self, idx, val, sub=0):
        self.slave.sdo_write(idx, sub, struct.pack('<i', val))

    def wr_u32(self, idx, val, sub=0):
        self.slave.sdo_write(idx, sub, struct.pack('<I', val))

    def wr_s8(self, idx, val, sub=0):
        self.slave.sdo_write(idx, sub, struct.pack('<b', val))

    # ---------- 状态 ----------
    def state_word(self):
        return self.rd_u16(0x6041)

    def fault(self):
        return bool(self.state_word() & STATUS_FAULT)

    def error(self):
        """错误码 603Fh."""
        return self.rd_u16(0x603F)

    def position(self):
        """实际位置 6064h (指令单位)."""
        return self.rd_s32(0x6064)

    def velocity(self):
        return self.rd_s32(0x606C)

    def mode_display(self):
        return self.rd_s8(0x6061)

    def status(self):
        """汇总当前状态为 dict."""
        return {
            'state_word': hex(self.state_word()),
            'error': hex(self.error()),
            'mode': self.mode_display(),
            'position': self.position(),
            'velocity': self.velocity(),
            'fault': self.fault(),
        }

    def _wait_status(self, want, mask=STATUS_MASK, timeout=5.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            sw = self.state_word()
            if (sw & mask) == want:
                return
            time.sleep(0.01)
        raise TimeoutError(f'状态字超时: 当前 0x{sw:04X}, 期望 0x{want:04X}')

    # ---------- 使能 / 停止 ----------
    def enable(self, timeout=5.0):
        """CiA402 状态机: 故障复位 → 0x06 → 0x07 → 0x0F."""
        sw = self.state_word()
        if sw & STATUS_FAULT:
            self.wr_u16(0x6040, CW_FAULT_RESET)
            time.sleep(0.1)
            self.wr_u16(0x6040, CW_DISABLE)
            self._wait_status(STATUS_READY, timeout=timeout)
        if (sw & STATUS_MASK) == STATUS_OP:
            return
        self.wr_u16(0x6040, CW_SHUTDOWN)
        self._wait_status(STATUS_READY, timeout=timeout)
        self.wr_u16(0x6040, CW_SWITCH_ON)
        self._wait_status(STATUS_SWITCHED, timeout=timeout)
        self.wr_u16(0x6040, CW_ENABLE_OP)
        self._wait_status(STATUS_OP, timeout=timeout)

    def disable(self):
        """断使能(自由停车)."""
        self.wr_u16(0x6040, CW_DISABLE)

    def stop(self):
        """快速停机 0x0002 (减速停止, 保持使能)."""
        self.wr_u16(0x6040, CW_QUICK_STOP)

    # ---------- 操作模式 ----------
    def set_mode(self, mode):
        """写 6060h 并确认 6061h. mode: 1=PP 6=HM 8=CSP ..."""
        self.wr_s8(0x6060, mode)
        for _ in range(100):
            if self.rd_s8(0x6061) == mode:
                self._mode = mode
                return
            time.sleep(0.02)
        raise TimeoutError(f'模式切换失败: 6061h={self.rd_s8(0x6061)}')

    # ---------- 软限位 (607Dh) ----------
    def get_limits(self):
        return self.rd_s32(0x607D, 1), self.rd_s32(0x607D, 2)

    def set_limits(self, lo, hi):
        """写入软限位 607D-01h/02h. 需 Pre-OP 状态, 断电不保存(每次连接重设)."""
        if lo >= hi:
            raise ValueError(f'下限 {lo} 必须小于上限 {hi}')
        self.master.state = pysoem.PREOP_STATE
        self.master.write_state()
        if self.master.state_check(pysoem.PREOP_STATE, timeout=50000) != pysoem.PREOP_STATE:
            raise RuntimeError('进入 Pre-Operational 失败(写软限位需 Pre-OP 状态)')
        self.wr_s32(0x607D, lo, sub=1)
        self.wr_s32(0x607D, hi, sub=2)

    def check(self, target):
        """主站侧软限位校验(相对运动用: 当前+增量)."""
        lo, hi = self.get_limits()
        if lo != DEFAULT_LIMIT_LO or hi != DEFAULT_LIMIT_HI:
            if not (lo <= target <= hi):
                raise RuntimeError(f'目标 {target} 超出软限位 [{lo}, {hi}]')

    # ---------- 位置运动 (PP) ----------
    def move_abs(self, pos, speed, acc=0, dec=0, wait=False, timeout=30.0):
        """绝对运动到 pos (指令单位). 6040h bit6=0 绝对, bit4 上升沿触发."""
        self.enable()
        self.set_mode(MODE_PP)
        self.check(pos)
        self.wr_u32(0x6081, speed)
        if acc:
            self.wr_s32(0x6083, acc)
        if dec:
            self.wr_s32(0x6084, dec)
        self.wr_s32(0x607A, pos)
        self.wr_u16(0x6040, CW_ENABLE_OP)
        self.wr_u16(0x6040, CW_ENABLE_OP | 0x10)   # bit4=1 触发
        self._wait_setpt_ack()
        self.wr_u16(0x6040, CW_ENABLE_OP)          # bit4=0 应答
        if wait:
            self._wait_arrive(timeout)

    def move_rel(self, dist, speed, acc=0, dec=0, wait=False, timeout=30.0):
        """相对运动 dist (可负). 内部按 当前位置+dist 做软限位校验."""
        self.check(self.position() + dist)
        self.move_abs(self.position() + dist, speed, acc, dec, wait, timeout)

    def _wait_setpt_ack(self, timeout=5.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.state_word() & STATUS_SETPT_ACK:
                return
            time.sleep(0.01)
        raise TimeoutError('PP 新位置点应答超时')

    def _wait_arrive(self, timeout=30.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.fault():
                raise RuntimeError(f'运动过程报警, 错误码 0x{self.error():04X}')
            if self.state_word() & STATUS_TARGET_REACHED:
                return
            time.sleep(0.01)
        raise TimeoutError('运动超时未到达')

    # ---------- 设零点 (HM) ----------
    def home(self, method=35, offset=0):
        """
        设零点: 方法 35/37 = 以当前位置为原点(电机不转).
        完成后实际位置变为 0(或 +offset). 断电是否保留取决于 P00.15 绝对值模式.
        """
        self.enable()
        self.set_mode(MODE_HM)
        self.wr_s8(0x6098, method)
        self.wr_s32(0x607C, offset)
        self.wr_u16(0x6040, CW_ENABLE_OP | 0x10)   # 原点运动开始
        deadline = time.time() + 10.0
        while time.time() < deadline:
            if self.state_word() & STATUS_SETPT_ACK:
                break
            time.sleep(0.01)
        return self.position()

    # ---------- 循环同步位置 (CSP, 走 PDO) ----------
    # RXPDO1(1600h): 6040h(2B)+607Ah(4B)+60B8h(2B)=8B
    # TXPDO1(1A00h): 603Fh(2)+6041h(2)+6061h(1)+6064h(4)+60B9h(2)+60BAh(4)+60FDh(4)=19B
    def csp_run(self, pos, seconds=5.0):
        """CSP 循环同步位置: 持续向 607Ah(PDO) 发 pos 并回读实际位置."""
        self.enable()
        self.set_mode(MODE_CSP)
        out = bytearray(len(self.slave.output))
        if len(out) < 6:
            raise RuntimeError('RXPDO1 未映射 607Ah')

        def set_target(p):
            struct.pack_into('<H', out, 0, CW_ENABLE_OP)
            struct.pack_into('<i', out, 2, p)
            self.slave.output = bytes(out)
            self.master.send_processdata()

        print(f'CSP 运行 {seconds}s, 目标 {pos}')
        t0 = time.time()
        while time.time() - t0 < seconds:
            set_target(pos)
            self.master.receive_processdata(timeout=2000)
            if len(self.slave.input) >= 9:
                act = struct.unpack_from('<i', self.slave.input, 5)[0]
                print(f'  目标 {pos} 实际 {act} 偏差 {act - pos}')
            time.sleep(self.cycle)
        set_target(struct.unpack_from('<i', self.slave.input, 5)[0]
                   if len(self.slave.input) >= 9 else pos)

    # ---------- 电子齿轮 / 绝对值 ----------
    def set_feed(self, units_per_rev):
        """6092-01h 每转指令脉冲数. 与 608Fh 不等时构成电子齿轮, 断电重启生效."""
        res = self.rd_u32(0x608F, 1)
        self.wr_u32(0x6092, units_per_rev, sub=1)
        return res, units_per_rev

    def abs_mode(self):
        """读 P00.15(2015h): 0=增量 1=多圈线性 2=多圈旋转 3=单圈."""
        return self.rd_u32(0x2015)

    def abs_set(self, value):
        """写 P00.15: 1=开绝对值(断电重启生效), 9=多圈清零+复位报警(先机械归零+断使能)."""
        self.wr_u32(0x2015, value)


# ---------------- 便捷函数 ----------------
def load_config_limits():
    """从 l3ec_config.json 读软限位 [lo, hi], 无配置返回 None."""
    try:
        with open(CONFIG_FILE, encoding='utf-8') as f:
            limits = __import__('json').load(f).get('limits')
        if limits and len(limits) == 2:
            return int(limits[0]), int(limits[1])
    except Exception:
        pass
    return None


def create_from_config():
    """便捷入口: 自动读配置文件软限位并连接."""
    d = L3ECDrive(limits=load_config_limits())
    d.connect()
    return d


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description='L3EC 库自测(命令行入口)')
    p.add_argument('cmd', nargs='?', default='status', help='status/enable/disable/...')
    args = p.parse_args()
    with create_from_config() as d:
        print(d.status())
        if args.cmd == 'enable':
            d.enable()
            print('已使能')
        elif args.cmd == 'disable':
            d.disable()
            print('已断使能')
