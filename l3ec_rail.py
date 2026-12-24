# -*- coding: utf-8 -*-
"""雷赛 L3EC-400 伺服 + 滚珠丝杆导轨(EtherCAT / CoE / CiA402)运动控制库.

设计要点
--------
- 连接后默认停在 PREOP: 位置/参数 SDO 读取在 PREOP 下最可靠
  (pysoem 在 OP 下读 32 位对象会报错, PREOP 下已验证全部可读).
- 需要运动时才进 OP + 使能; 运动结束 disable 自动回 INIT(防 Er81B 看门狗误报).
- 单位换算: 标定 67137 指令单位/mm (2026-08-15 三次实测合并: 67405600 单位 = 1004mm).
- 全流程 1ms PDO 喂狗, 控制字/参数全走 SDO(该从站 PDO 通路已验证不通, SDO 是唯一路径).

函数索引(对照需求)
------------------
1. 读取底层位置:   get_position_units() / get_position_mm() / get_encoder_position()
2. 设置运动速度:   set_velocity(mm_s) / move_*(speed=...)
3. 设置运动方向:   move_rel(direction=+1/-1) 或 move_rel(mm 取负)
4. 设置运动距离:   move_rel(mm=...) / move_abs(mm=...) / move_rel(units=...)
5. 市面库常见能力: enable/disable/estop/fault_reset、jog、stop、home、
                   set_soft_limits/set_watchdog、get_status 状态解析、单位换算、
                   上下文管理 with。

用法示例
--------
    with L3ECRail() as rail:
        print(rail.get_position_mm())
        rail.enable()
        rail.move_rel(100.0, speed=30.0, direction=1)   # 正向 100mm
        rail.disable()
"""
import pysoem
import struct
import sys
import time

sys.stdout.reconfigure(encoding='gbk', errors='replace')

# ---- 常量(实测标定) ---------------------------------------------------------
UNITS_PER_REV = 8_388_608      # 1 转 = 8388608 指令单位(6092-01, 默认电子齿轮)
ENCODER_PER_REV = 131_072      # 每转编码器计数(608F-01, 实际编码器分辨率)
UNITS_PER_MM = 67_137          # 实测标定: 67137 指令单位 = 1mm
MM_PER_UNIT = 1.0 / UNITS_PER_MM

_CYCLE = 0.001                 # PDO 喂狗周期
_WD_MS = 1000                  # 看门狗(ms), 100ms 太短会误报 Er81B

# ---- 上位机(雷赛调试软件)试运行参数模板 -------------------------------------
# 键名/单位与上位机"位置JOG/参数总表"完全一致, 顶层改这份 dict 再调 apply_config 即可.
# 参考: 2603h=P06.03 JOG试机指令转矩(%) 2604h=P06.04 JOG试机指令速度(r/min)
#       2621h=P06.21 试运行等待时间(ms)  2622h=P06.22 试运行循环次数(次)
#       2625h=P06.25 试运行加减速时间(ms/1000rpm) 2003h=P00.03 刚性 2004h=P00.04 惯量比(%)
CONFIG_TEMPLATE = {
    'jog_speed_rpm': 124,             # P06.04 JOG试机指令速度, r/min
    'jog_acc_ms_per_1000rpm': 1000,   # P06.25 试运行加减速时间, ms/(1000rpm)
    'jog_torque_pct': 300,            # P06.03 JOG试机指令转矩, %
    'recip_times': 5,                 # P06.22 试运行循环次数, 次
    'recip_wait_ms': 300,             # P06.21 试运行等待时间, ms
    'inertia_ratio_pct': 800,         # P00.04 惯量比, %
    'rigidity': 11,                   # P00.03 刚性, 0~31
}
# 各键的允许范围(与手册一致), 用于 apply_config 校验
_CONFIG_RANGES = {
    'jog_speed_rpm': (0, 10000),
    'jog_acc_ms_per_1000rpm': (0, 10000),
    'jog_torque_pct': (0, 350),
    'recip_times': (0, 32767),
    'recip_wait_ms': (0, 30000),
    'inertia_ratio_pct': (0, 20000),
    'rigidity': (0, 31),
}
_CONFIG_INDEX = {
    'jog_speed_rpm': 0x2604,          # P06.04
    'jog_acc_ms_per_1000rpm': 0x2625, # P06.25
    'jog_torque_pct': 0x2603,         # P06.03
    'recip_times': 0x2622,            # P06.22
    'recip_wait_ms': 0x2621,          # P06.21
    'inertia_ratio_pct': 0x2004,      # P00.04
    'rigidity': 0x2003,               # P00.03
}


class L3ECRailError(Exception):
    """库异常: 连接/状态机/运动/读取失败统一抛此异常."""


def pick_adapter():
    """自动选择有线网卡(排除 wifi/虚拟/loopback)."""
    ads = pysoem.find_adapters()
    wired = [a for a in ads
             if not any(k in a.desc.lower() for k in (b'wifi', b'wi-fi', b'wireless', b'bluetooth',
                                                      b'virtual', b'wan', b'loopback'))
             and any(k in a.desc.lower() for k in (b'realtek', b'intel', b'ethernet', b'pcie',
                                                   b'gbe', b'gigabit'))]
    return (wired[0] if wired else ads[0]).name


class L3ECRail:
    """雷赛 L3EC-400 导轨单轴运动控制接口(CiA402)."""

    # ---------- 连接 / 关闭 ----------
    def __init__(self, adapter=None, cycletime=_CYCLE):
        """连接从站并进入 PREOP(可读位置/配置, 不使能)."""
        self._cycle = cycletime
        self._m = pysoem.Master()
        self._m.open(adapter or pick_adapter())
        if self._m.config_init() <= 0:
            self._m.close()
            raise L3ECRailError('未发现从站')
        self._s = self._m.slaves[0]
        self._m.config_map()
        try:
            self._m.config_dc()
            self._s.dc_sync(True, sync0_cycle_time=1_000_000)
        except Exception as e:
            print(f'DC FAIL: {e}')
        self._out = bytearray(len(self._s.output))
        self._last = [0.0]
        self._closed = False
        self._sl = None               # 软限位缓存 (min_mm, max_mm), set_soft_limits 写入

        # 进 PREOP
        self._m.state = pysoem.PREOP_STATE
        self._m.write_state()
        if self._m.state_check(pysoem.PREOP_STATE, timeout=30000) != pysoem.PREOP_STATE:
            self._m.close()
            raise L3ECRailError('进 PREOP 失败')

        # 看门狗 + 残留报警复位
        self.set_watchdog(_WD_MS)
        if self.has_alarm():
            print(f'!! 残留报警 {self.get_alarm():04X}, 自动复位')
            self.fault_reset()

    def close(self):
        """断使能并回 INIT(防 Er81B), 关闭网卡."""
        if self._closed:
            return
        self._closed = True
        try:
            self._wr(0x6040, 0x0000)
        except Exception:
            pass
        ok = False
        for attempt in range(3):
            try:
                self._m.state = pysoem.INIT_STATE
                self._m.write_state()
                if self._m.state_check(pysoem.INIT_STATE, timeout=5000) == pysoem.INIT_STATE:
                    ok = True
                    break
            except Exception:
                pass
            time.sleep(0.5)
        if not ok:  # 兜底回 SAFEOP(无过程数据要求, 避免停帧触发看门狗)
            try:
                self._m.state = pysoem.SAFEOP_STATE
                self._m.write_state()
                self._m.state_check(pysoem.SAFEOP_STATE, timeout=5000)
            except Exception:
                pass
        self._m.close()
 
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    @property
    def slave_name(self):
        return str(self._s.name)

    @property
    def is_preop(self):
        return self._m.state_check(pysoem.PREOP_STATE, timeout=0) == pysoem.PREOP_STATE

    @property
    def is_op(self):
        return self._m.state_check(pysoem.OP_STATE, timeout=0) == pysoem.OP_STATE

    # ---------- 底层 SDO / PDO ----------
    def _rd(self, idx, sub=0, fmt='<H'):
        """SDO 读并解包. 先带 size 试读(OP 下 32 位对象的绕过方案), 失败回退."""
        size = struct.calcsize(fmt)
        try:
            return struct.unpack(fmt, self._s.sdo_read(idx, sub, size=size))[0]
        except Exception:
            try:
                return struct.unpack(fmt, self._s.sdo_read(idx, sub))[0]
            except Exception as e:
                raise L3ECRailError(f'读 {idx:04X}-{sub:02X} 失败: {e}')

    def _wr(self, idx, val, sub=0, fmt='<H'):
        if self._closed:
            raise L3ECRailError(f'网卡已关闭, 写 {idx:04X}-{sub:02X} 无效')
        try:
            self._s.sdo_write(idx, sub, struct.pack(fmt, val))
        except Exception as e:
            raise L3ECRailError(f'写 {idx:04X}-{sub:02X} 失败: {e}')

    def _tick(self):
        """1ms PDO 喂狗."""
        now = time.perf_counter()
        dt = now - self._last[0]
        if dt < self._cycle:
            while time.perf_counter() - now < self._cycle - dt:
                pass
        self._last[0] = time.perf_counter()
        self._s.output = bytes(self._out)
        self._m.send_processdata()
        self._m.receive_processdata(timeout=0)

    def tick(self):
        """公开喂狗接口(1ms PDO). 使用 block=False 或自定义循环时需周期调用, 否则看门狗超时报警."""
        self._tick()

    def _sw(self):
        """状态字 6041h."""
        return self._rd(0x6041)

    def _wait_sw(self, mask, val, timeout=5.0):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            w = self._sw()
            if (w & mask) == val:
                return w
        return self._sw()

    # ---------- 单位换算 ----------
    @staticmethod
    def mm_to_units(mm):
        if not isinstance(mm, (int, float)) or isinstance(mm, bool) \
                or mm != mm or mm in (float('inf'), float('-inf')):
            raise L3ECRailError(f'非法距离值: {mm!r}')
        v = round(mm * UNITS_PER_MM)
        if not -2**31 <= v <= 2**31 - 1:
            raise L3ECRailError(f'距离 {mm}mm 超 int32 范围(±{2**31//UNITS_PER_MM:.0f}mm)')
        return v

    @staticmethod
    def units_to_mm(units):
        return units * MM_PER_UNIT

    @staticmethod
    def units_to_rev(units):
        return units / UNITS_PER_REV

    @staticmethod
    def rev_to_units(rev):
        return round(rev * UNITS_PER_REV)

    # ---- rpm / ms-per-1000rpm 换算(与上位机单位一致) ----
    @staticmethod
    def _chk_raw(v, name):
        """校验非负数值 → 四舍五入取整(供换算结果用). 非法抛 L3ECRailError."""
        if not isinstance(v, (int, float)) or isinstance(v, bool) \
                or v != v or v in (float('inf'), float('-inf')):
            raise L3ECRailError(f'{name} 非法: {v!r}')
        if v < 0:
            raise L3ECRailError(f'{name} 不能为负: {v}')
        return round(v)

    @staticmethod
    def rpm_to_units_s(rpm):
        """电机转速 rpm → 指令单位/s(PP 6081h 用). 1rpm = UNITS_PER_REV/60 units/s."""
        return L3ECRail._chk_raw(rpm * UNITS_PER_REV / 60.0, 'rpm')

    @staticmethod
    def units_s_to_rpm(u):
        """指令单位/s → 电机转速 rpm."""
        return u / UNITS_PER_REV * 60.0

    @staticmethod
    def rpm_to_mm_s(rpm):
        """电机转速 rpm → 工作台 mm/s(基于实测标定 67137 单位/mm)."""
        return rpm * UNITS_PER_REV / UNITS_PER_MM / 60.0

    @staticmethod
    def mm_s_to_rpm(mm_s):
        """工作台 mm/s → 电机转速 rpm."""
        return mm_s * UNITS_PER_MM / UNITS_PER_REV * 60.0

    @staticmethod
    def ms_per_1000rpm_to_acc_units_s2(ms):
        """试运行加减速时间 ms/(1000rpm) → 加速度 指令单位/s²(6083h 用).
        含义: 从 0 加速到 1000rpm 用时 ms 毫秒. 换算: 1000rpm/ms = 10^6/ms rpm/s."""
        if not isinstance(ms, (int, float)) or isinstance(ms, bool) \
                or ms != ms or ms in (float('inf'), float('-inf')) or ms < 0:
            raise L3ECRailError(f'加减速时间非法: {ms!r}')
        if ms == 0:
            raise L3ECRailError('加减速时间不能为 0')
        return round(10**6 / ms * UNITS_PER_REV / 60.0)

    @staticmethod
    def acc_units_s2_to_ms_per_1000rpm(a):
        """加速度 指令单位/s² → ms/(1000rpm)."""
        if a <= 0:
            raise L3ECRailError(f'加速度非法: {a}')
        return round(10**6 / (a * 60.0 / UNITS_PER_REV))

    # ---------- 模式 ----------
    def set_mode(self, mode):
        """切换操作模式: 1=PP 3=PV 4=PT 6=HM(该驱动编码). 非法模式抛错."""
        if mode not in (1, 3, 4, 6):
            raise L3ECRailError(f'非法操作模式 {mode}: 该驱动支持 1=PP 3=PV 4=PT 6=HM')
        self._wr(0x6060, mode, 0, '<b')

    def get_mode(self):
        """当前模式 6061h."""
        return self._rd(0x6061, 0, '<b')

    # ---------- 402 状态机 ----------
    def fault_reset(self):
        """故障复位(清除 603F 报警). PREOP/OP 下均有效."""
        self._wr(0x6040, 0x0000)
        time.sleep(0.1)
        self._wr(0x6040, 0x0080)      # fault reset 上升沿
        time.sleep(0.5)
        self._wr(0x6040, 0x0000)
        time.sleep(0.2)

    def _enter_op(self):
        # 报警(如 821B 看门狗超时)状态下从站拒绝回 OP, 先尝试复位(PREOP 下复位可能无效)
        if self.has_alarm():
            self.fault_reset()
        for st in (pysoem.SAFEOP_STATE, pysoem.OP_STATE):
            self._m.state = st
            self._m.write_state()
            if self._m.state_check(st, timeout=50000) != st:
                raise L3ECRailError(f'进 {st} 失败')
        # OP 下残留报警的 fault reset 才有效(实测 8301=Er102 堵转需
        # 回 INIT 再进 OP 后复位才清除; 仍失败则需断电重启)
        if self.has_alarm():
            self.fault_reset()
            if self.has_alarm():
                raise L3ECRailError(
                    f'报警 {self.get_alarm():04X} 无法软复位, 需断电重启'
                    f'(实测 8301=Er102 堵转重新上电才清除)')

    def _sync_mode(self, mode, timeout=2.0):
        """使能后确保实际模式 6061 == 目标模式.

        实测 2026-08-16: 写 6060 不保证 6061 同步(驱动存在竞态, PREOP/OP 下
        写均可能不生效); 可靠机制是"空 PP 触发"(607A=当前位置 + 0x5F)会让
        6061 同步为 6060 值. 同步失败抛错."""
        self._wr(0x607A, self.get_position_units(), 0, '<i')
        self._wr(0x6040, 0x005F)
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            if self.get_mode() == mode:
                break
            time.sleep(0.02)
        self._wr(0x6040, 0x000F)             # 清触发位
        if self.get_mode() != mode:
            raise L3ECRailError(
                f'模式同步失败: 6061={self.get_mode()} 目标={mode} '
                f'(6060={self._rd(0x6060, 0, "<b")}) 6041={self._sw():04X}')

    def enable(self, mode=1):
        """进 OP 并按官方序列使能(默认 PP 模式). 已在 OP 且模式一致时幂等.

        实测 2026-08-16: 6060(目标模式)与 6061(实际模式)同步存在竞态, 使能后
        若 6061 != mode 会用"空 PP 触发"强制同步, 保证后续 PP 定位/点动可靠.
        PV 模式下 PP 触发会假成功(bit12 置位但电机不动), 故模式同步是必须的."""
        if not (self.is_op and self.get_mode() == mode):
            self.set_mode(mode)                # 写目标模式(不保证立即同步)
        if not self.is_op:                     # 幂等: 已 OP 不再重进
            self._enter_op()
        self._wr(0x6040, 0x0000)
        self._wait_sw(0x250, 0x250, 3.0)
        self._wr(0x6040, 0x0006)
        self._wait_sw(0x231, 0x231, 3.0)
        self._wr(0x6040, 0x0007)
        self._wait_sw(0x233, 0x233, 3.0)
        self._wr(0x6040, 0x000F)
        w = self._wait_sw(0x237, 0x237, 5.0)
        if (w & 0x237) != 0x237:
            raise L3ECRailError(f'使能失败: 6041={w:04X} 603F={self.get_alarm():04X}')
        if self.get_mode() != mode:            # 模式同步兜底(空 PP 触发)
            self._sync_mode(mode)
        return True

    def disable(self, wait=15.0):
        """断使能(运动停止+断使能时从站固件较忙, 多等)并回 INIT. 已关闭时幂等返回."""
        if self._closed:
            return
        try:
            self._wr(0x6040, 0x0000)
            self._wait_sw(0x250, 0x250, wait)
        finally:
            self.close()  # close 内部会回 INIT 防 Er81B

    def estop(self):
        """急停: 立即断使能并回 INIT."""
        self.disable(wait=5.0)

    # ---------- 读取(函数1: 底层位置/状态) ----------
    def get_position_units(self):
        """位置实际值(指令单位) 6064h."""
        return self._rd(0x6064, 0, '<i')

    def get_position_mm(self):
        """位置实际值(毫米) = 6064h × 标定."""
        return self.units_to_mm(self.get_position_units())

    def get_encoder_position(self):
        """编码器实际值(计数) 6063h; 转数 = 该值 / ENCODER_PER_REV."""
        return self._rd(0x6063, 0, '<i')

    def get_position_rev(self):
        """位置实际值(转) = 6064h / 8388608."""
        return self.units_to_rev(self.get_position_units())

    def get_statusword(self):
        """原始状态字 6041h."""
        return self._sw()

    def get_status(self):
        """解析 6041h 状态字 → dict."""
        w = self._sw()
        return {
            'hex': f'{w:04X}',
            'ready_to_switch_on': bool(w & 0x0001),
            'switched_on': bool(w & 0x0002),
            'operation_enabled': bool(w & 0x0004),
            'fault': bool(w & 0x0008),
            'voltage_enabled': bool(w & 0x0010),
            'quick_stop': bool(w & 0x0020),
            'switch_on_disabled': bool(w & 0x0040),
            'warning': bool(w & 0x0080),
            'remote': bool(w & 0x0200),
            'target_reached': bool(w & 0x0400),
            'internal_limit_active': bool(w & 0x0800),
            'pp_setpoint_ack': bool(w & 0x1000),   # PP: 目标已接收
            'moving': not bool(w & 0x0400),         # 简化: 未到位视为运动中
        }

    def get_alarm(self):
        """错误码 603Fh(0 = 无报警)."""
        return self._rd(0x603F)

    def has_alarm(self):
        return self.get_alarm() != 0

    # ---------- 运动参数(函数2: 速度/加减速) ----------
    @staticmethod
    def _chk_uint(mm_s, name):
        """校验速度/加速度参数 → 指令单位(无符号 32 位). 负数/nan/超范围抛 L3ECRailError."""
        if not isinstance(mm_s, (int, float)) or isinstance(mm_s, bool) \
                or mm_s != mm_s or mm_s in (float('inf'), float('-inf')):
            raise L3ECRailError(f'{name} 非法: {mm_s!r}')
        if mm_s < 0:
            raise L3ECRailError(f'{name} 不能为负: {mm_s}')
        v = round(mm_s * UNITS_PER_MM)
        if v > 0xFFFFFFFF:
            raise L3ECRailError(f'{name} 超范围: {mm_s}')
        return v

    def set_velocity(self, mm_s):
        """协议速度 6081h(PP 运动速度, 单位指令单位/s). 需在运动前调用."""
        self._wr(0x6081, self._chk_uint(mm_s, '速度'), 0, '<I')

    def set_accel(self, mm_s2):
        """协议加速度 6083h."""
        self._wr(0x6083, self._chk_uint(mm_s2, '加速度'), 0, '<I')

    def set_decel(self, mm_s2):
        """协议减速度 6084h."""
        self._wr(0x6084, self._chk_uint(mm_s2, '减速度'), 0, '<I')

    def set_estop_decel(self, mm_s2):
        """急停减速度 6085h(仅急停用, 非运动速度!)."""
        self._wr(0x6085, self._chk_uint(mm_s2, '急停减速度'), 0, '<I')

    # ---------- 上位机试运行参数(config 调参, 单位与上位机完全一致) ----------
    def _wr_jog_obj(self, idx, val, name):
        """写 P 参数对象(实测为 u32, 对象单位即上位机单位, 直接写原值).

        注意: 实测 OP 状态写 2xxx 参数对象报 General error, 必须 PREOP 下写.
        apply_config 已在入口做状态守卫, 单参 set_* 均经 apply_config."""
        self._wr(idx, val, 0, '<I')

    def apply_config(self, cfg=None):
        """按 CONFIG_TEMPLATE 模板写全部试运行参数(单位与上位机一致: rpm/ms/%).
        须在 PREOP(未使能)状态调用——实测 OP 下写 2xxx 参数对象会失败.
        可传部分键的 dict, 未传的键不动; cfg=None 则写模板默认值.
        返回实际写入的 {键: 值} 摘要. 例: r.apply_config({'jog_speed_rpm': 200})."""
        if self.is_op:
            raise L3ECRailError('apply_config 须在 PREOP(未使能)状态调用, 请先 disable 或重连')
        if cfg is None:
            cfg = CONFIG_TEMPLATE
        if not isinstance(cfg, dict):
            raise L3ECRailError(f'config 须为 dict, 实际 {type(cfg).__name__}')
        unknown = set(cfg) - set(CONFIG_TEMPLATE)
        if unknown:
            raise L3ECRailError(f'未知配置键 {sorted(unknown)}; 合法键: {sorted(CONFIG_TEMPLATE)}')
        done = {}
        for key, val in cfg.items():
            lo, hi = _CONFIG_RANGES[key]
            if not isinstance(val, (int, float)) or isinstance(val, bool) \
                    or val != val or val in (float('inf'), float('-inf')):
                raise L3ECRailError(f'{key} 非法: {val!r}')
            if not lo <= val <= hi:
                raise L3ECRailError(f'{key} 超出范围 [{lo}, {hi}]: {val}')
            self._wr_jog_obj(_CONFIG_INDEX[key], round(val), key)
            done[key] = val
        return done

    def set_jog_speed_rpm(self, rpm):
        """P06.04 JOG试机指令速度(上位机单位 r/min)."""
        return self.apply_config({'jog_speed_rpm': rpm})

    def set_jog_acc_ms_per_1000rpm(self, ms):
        """P06.25 试运行加减速时间(上位机单位 ms/(1000rpm))."""
        return self.apply_config({'jog_acc_ms_per_1000rpm': ms})

    def set_jog_torque_pct(self, pct):
        """P06.03 JOG试机指令转矩(上位机单位 %)."""
        return self.apply_config({'jog_torque_pct': pct})

    def set_recip_times(self, n):
        """P06.22 试运行循环次数(次)."""
        return self.apply_config({'recip_times': n})

    def set_recip_wait_ms(self, ms):
        """P06.21 试运行等待时间(ms)."""
        return self.apply_config({'recip_wait_ms': ms})

    def set_inertia_ratio(self, pct):
        """P00.04 惯量比(上位机单位 %, 负载惯量/电机惯量×100)."""
        return self.apply_config({'inertia_ratio_pct': pct})

    def set_rigidity(self, v):
        """P00.03 刚性(0~31, 上位机"实时自动调整"用)."""
        return self.apply_config({'rigidity': v})

    def set_soft_limits(self, min_mm, max_mm):
        """软限位 607Dh(单位 mm, 内部转指令单位). 若当前位置已超出新限位会打印警告:
        该驱动器在位置超出软限位时 PP 定位会被静默拒绝(应答后不执行)."""
        self._wr(0x607D, self.mm_to_units(min_mm), 1, '<i')
        self._wr(0x607D, self.mm_to_units(max_mm), 2, '<i')
        self._sl = (float(min_mm), float(max_mm))   # 缓存供运动前目标校验
        cur = self.units_to_mm(self.get_position_units())
        if not (min_mm - 0.5 <= cur <= max_mm + 0.5):
            print(f'!! 警告: 当前位置 {cur:.2f}mm 超出新软限位 [{min_mm}, {max_mm}], '
                  f'PP 定位会被驱动器拒绝(应先移动回限位内或临时放宽限位)')

    def _check_target(self, target_units, tag):
        """运动前校验目标是否在软限位内(库侧拦截, 避免驱动器静默拒绝 PP)."""
        if self._sl is None:
            return
        lo, hi = self._sl
        tmm = self.units_to_mm(target_units)
        if not (lo - 0.1 <= tmm <= hi + 0.1):
            raise L3ECRailError(f'{tag} 目标 {tmm:.2f}mm 超出软限位 [{lo:.0f}, {hi:.0f}]mm, '
                                f'驱动器会拒绝定位')

    def set_watchdog(self, ms):
        """看门狗: PDI/过程数据看门狗 + 屏蔽对象 + 5010."""
        if not isinstance(ms, (int, float)) or isinstance(ms, bool) \
                or ms != ms or ms < 0:
            raise L3ECRailError(f'看门狗时间非法: {ms!r}')
        ms = int(ms)
        self._s.set_watchdog('pdi', ms)
        self._s.set_watchdog('processdata', ms)
        for idx, sub, val in [(0x5004, 0x09, 0), (0x5004, 0x0B, 0),
                              (0x5004, 0x0D, 0), (0x5010, 0x00, ms)]:
            try:
                self._s.sdo_write(idx, sub, struct.pack('<H', val))
            except Exception:
                pass

    # ---------- 运动(函数3/4: 方向 + 距离) ----------
    def _pp_wait_ack(self, timeout=5.0):
        """PP 触发后等驱动确认接收目标(6041h bit12 setpoint ack).

        检测"静默拒绝": 目标超软限位等场景驱动短暂置位 ack 后丢弃(bit12 曾置位又清零),
        或从未置位 → 抛 L3ECRailError, 避免调用者误以为运动成功."""
        seen = False
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            w = self._sw()
            if w & 0x1000:
                seen = True
                return True
        self._wr(0x6040, 0x000F)             # 清触发位, 保证库可续用
        raise L3ECRailError(f'PP 目标未被驱动器接收(被拒绝/触发未生效): 6041={self._sw():04X}')

    def _pp_wait_ack_clear(self, timeout=3.0):
        """清触发后等驱动清 bit12(确保下一次触发不被忽略)."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            if not (self._sw() & 0x1000):
                return True
        return False

    def move_rel(self, mm=None, units=None, speed=None, acc=None, dec=None,
                 direction=1, block=True, timeout=120):
        """PP 相对定位. 距离可给 mm 或 units; direction=+1 正向 / -1 反向.

        block=True 需已 enable(): 未使能立即抛错(避免 PREOP 下挂死).
        目标超出软限位在库侧拦截抛错; 驱动器静默拒绝由 ack 校验兜底.
        返回实际写入的目标增量(指令单位)."""
        if units is None:
            if mm is None:
                raise L3ECRailError('move_rel 需要 mm 或 units 参数')
            units = self.mm_to_units(mm)
        if direction < 0:
            units = -units
        if units == 0:                       # 零位移: 驱动器会拒绝零位移 PP 触发, 直接返回
            return 0
        if block:
            st = self.get_status()
            if not st['operation_enabled']:
                raise L3ECRailError('move_rel(block=True) 需先 enable(), 当前未使能')
            if self.get_mode() != 1:
                raise L3ECRailError(
                    f'move_rel 需 PP 模式, 当前 6061={self.get_mode()} '
                    f'(PV 下 PP 触发会假成功: bit12 置位但电机不动)')
            self._check_target(self.get_position_units() + units, 'move_rel')
            self._pp_wait_ack_clear()          # 触发前清残留 ack(防上次触发残留导致静默失败)
        if speed:
            self.set_velocity(speed)
        if acc:
            self.set_accel(acc)
            self.set_decel(dec if dec is not None else acc)
        self._wr(0x607A, units, 0, '<i')
        self._wr(0x6040, 0x005F)      # bit4 新位置点 + bit6 相对运动
        if block:
            self._pp_wait_ack()        # 等驱动确认接收新目标(bit12); 被拒/未接收抛错
            self._wr(0x6040, 0x000F)  # 清触发位
            self.wait_arrived(timeout)
            self._pp_wait_ack_clear()  # 等 bit12 清零, 保证下次触发有效
        return units

    def move_abs(self, mm=None, units=None, speed=None, acc=None, dec=None,
                 block=True, timeout=120):
        """PP 绝对定位(需未使能状态调用, 内部自动使能).

        目标坐标 = 当前实际位置 + 给定增量(该驱动无独立原点, "绝对"以当前为参考).
        目标超出软限位在库侧拦截抛错. 返回目标绝对坐标(指令单位)."""
        cur = self.get_position_units()          # PREOP 下读(PREOP 可靠)
        if units is None:
            if mm is None:
                raise L3ECRailError('move_abs 需要 mm 或 units 参数')
            units = self.mm_to_units(mm)
        target = cur + units
        if target == cur:                    # 目标=当前: 无需运动, 直接返回
            return target
        if block:
            self._check_target(target, 'move_abs')
            self._pp_wait_ack_clear()          # 触发前清残留 ack
        self.enable(mode=1)
        if speed:
            self.set_velocity(speed)
        if acc:
            self.set_accel(acc)
            self.set_decel(dec if dec is not None else acc)
        self._wr(0x607A, target, 0, '<i')
        self._wr(0x6040, 0x001F)      # bit4 新位置点, bit6=0 绝对
        if block:
            self._pp_wait_ack()        # 等驱动确认接收目标; 被拒/未接收抛错
            self._wr(0x6040, 0x000F)  # 清触发位
            self.wait_arrived(timeout)
            self._pp_wait_ack_clear()
        return target

    def jog(self, speed_mm_s=None, direction=1, duration=None, speed_rpm=None):
        """PV 速度模式点动(需未使能状态调用, 内部自动使能). duration 给定则到时自动停.

        duration<=0: 直接返回不启动运动(避免零时长点动后电机继续跑).
        speed_mm_s 与 speed_rpm 二选一(单位分别 mm/s 与 r/min, 与上位机一致).
        PV 速度 60FFh 带符号(负数反向), direction 仅作符号乘子.
        注: 该从站 6060h 模式值为 1=PP / 3=PV / 4=PT / 6=HM(非标准 CiA402)."""
        if duration is not None and duration <= 0:
            return
        if speed_rpm is not None:
            if speed_mm_s is not None:
                raise L3ECRailError('jog: speed_mm_s 与 speed_rpm 只能传一个')
            speed_mm_s = self.rpm_to_mm_s(speed_rpm)
        if not isinstance(speed_mm_s, (int, float)) or isinstance(speed_mm_s, bool) \
                or speed_mm_s != speed_mm_s or speed_mm_s in (float('inf'), float('-inf')):
            raise L3ECRailError(f'jog 速度非法: {speed_mm_s!r}')
        self.enable(mode=3)                # PV 速度模式
        self._wr(0x60FF, round(direction * speed_mm_s * UNITS_PER_MM), 0, '<i')
        self._wr(0x6040, 0x000F)          # 运行
        if duration:
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < duration:
                self._tick()
                if self.has_alarm():
                    self._wr(0x60FF, 0, 0, '<i')
                    raise L3ECRailError(f'jog 报警: 603F={self.get_alarm():04X}')
                time.sleep(0.001)
            self._wr(0x60FF, 0, 0, '<i')  # 速度归零自停

    def reciprocate(self, start_mm, end_mm, times=None, wait_ms=None,
                    speed_rpm=None, acc_ms=None, timeout=120):
        """PP 模式往复运动(对应上位机"往复运动-定位起终点运行").

        先定位到 start, 再在 start<->end 之间往返 times 次, 段间按 wait_ms 停顿.
        times/wait_ms/speed_rpm/acc_ms 不传时取驱动器当前 P06.22/P06.21/
        P06.04/P06.25 值(单位与上位机一致: 次/ms/rpm/ms每1000rpm).
        全程保持使能, 结束后不自动 disable. 软限位校验与 move_abs 相同."""
        if times is None:
            times = self._rd(0x2622, 0, '<I')   # P06.22 循环次数
        if wait_ms is None:
            wait_ms = self._rd(0x2621, 0, '<I')  # P06.21 等待间隔
        if speed_rpm is None:
            speed_rpm = self._rd(0x2604, 0, '<I')  # P06.04 试机指令速度
        if acc_ms is None:
            acc_ms = self._rd(0x2625, 0, '<I')   # P06.25 加减速时间(ms/1000rpm)
        if not isinstance(times, int) or times <= 0:
            raise L3ECRailError(f'往复循环次数非法: {times!r}')
        spd = self.rpm_to_mm_s(speed_rpm)
        acc = self.ms_per_1000rpm_to_acc_units_s2(acc_ms) / UNITS_PER_MM  # mm/s²
        self.enable(mode=1)                       # move_rel(block=True) 需已使能

        def _go(coord_mm):
            """从当前位置运动到绝对坐标 coord_mm(该驱动 PP 是增量式: 增量=目标-当前)."""
            cur_mm = self.get_position_mm()
            return self.move_rel(coord_mm - cur_mm, speed=spd, acc=acc, timeout=timeout)

        _go(start_mm)                             # 先就位起点
        for i in range(times):
            _go(end_mm)
            if wait_ms:
                self._wait_feed(wait_ms)
            _go(start_mm)
            if wait_ms and i < times - 1:
                self._wait_feed(wait_ms)
        return times

    def _wait_feed(self, ms):
        """阻塞等待期间以 1ms 周期喂 PDO 狗(防止 821B 看门狗报警)."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < ms / 1000.0:
            self._tick()
            time.sleep(0.001)

    def stop(self):
        """停止当前运动: PP 取消目标 / PV 速度归零(保持使能)."""
        if self.is_op:
            self._wr(0x6040, 0x000F)

    def wait_arrived(self, timeout=120):
        """等待 PP 到位(6041 bit10), 超时/报警抛异常(异常前清触发位, 保证库可续用)."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            w = self._sw()
            if w & 0x0400:
                return True
            if w & 0x0008 or self.get_alarm() != 0:
                self._wr(0x6040, 0x000F)
                raise L3ECRailError(f'运动异常: 6041={w:04X} 603F={self.get_alarm():04X}')
        self._wr(0x6040, 0x000F)
        raise L3ECRailError(f'运动超时({timeout}s) 6041={self._sw():04X}')

    # ---------- 回零 ----------
    def home(self, method=35, offset=0, timeout=60):
        """HM 回零. method=35: 当前位置记 0(电机不转), 已验证.

        返回 True(到位)."""
        self.set_mode(6)
        self._wr(0x6098, method, 0, '<b')
        self._wr(0x607C, offset, 0, '<i')
        self.enable()
        self._wr(0x6040, 0x001F)      # 触发回零
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            self._tick()
            w = self._sw()
            if (w & 0x1000) or (w & 0x0400):   # bit12 回零完成 / bit10 到位
                self._wr(0x6040, 0x000F)
                return True
            if w & 0x0008 or self.get_alarm() != 0:
                raise L3ECRailError(f'回零异常: 6041={w:04X} 603F={self.get_alarm():04X}')
        raise L3ECRailError(f'回零超时 6041={self._sw():04X}')

    def go_to_origin(self, speed=None, timeout=120):
        """移回原点: 运动到 6064h=0(HM35 设零点处), 返回移动量(指令单位).

        speed 缺省时沿用当前协议速度; 移动完成后自动断使能回 INIT."""
        cur = self.get_position_units()
        if cur == 0:
            print('已在原点')
            return 0
        print(f'当前位置 {cur} 单位 ({self.units_to_mm(cur):.3f} mm), 移回原点...')
        self.enable()
        self.move_rel(units=-cur, speed=speed, block=True, timeout=timeout)
        self.disable()
        return cur


if __name__ == '__main__':
    # 自检: 只读演示(连接 + 读位置/状态, 不动电机)
    with L3ECRail() as rail:
        print(f'从站: {rail.slave_name}')
        print(f'位置(指令单位) = {rail.get_position_units()}')
        print(f'位置(mm)       = {rail.get_position_mm():.4f}')
        print(f'位置(转)       = {rail.get_position_rev():.6f}')
        print(f'编码器计数     = {rail.get_encoder_position()}')
        print(f'状态字         = {rail.get_statusword():04X}')
        print(f'报警           = {rail.get_alarm():04X}')
        print(f'状态解析       = {rail.get_status()}')
    print('库自检完成, 已回 INIT')
