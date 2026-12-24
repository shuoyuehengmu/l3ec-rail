# -*- coding: utf-8 -*-
"""正向运动边界探测: 从原点低速推向正端机械限位, 实测导轨真实边界.

策略
----
- 阶段A: PV 点动 +50mm/s 逼近, 到 ~1900mm 处开始降速;
- 阶段B: +10mm/s 慢速试探, 直到位置停滞(撞端)或驱动报警(跟随误差);
- 记录撞端前到达的最大位置 = 真实机械边界; 随后低速回原点.
- 安全: 软限位放宽到 [0, 2200] mm 仅作兜底, 预期机械边界 ~2000mm,
  软限位不会先于机械边界触发; 若实测停在了 2200 附近, 说明被软限位兜住, 需警惕.

用法: python l3ec_boundary_probe.py
"""
import sys
import time
from l3ec_rail import L3ECRail, UNITS_PER_MM

sys.stdout.reconfigure(encoding='gbk', errors='replace', line_buffering=True)

DECEL_MM = 1900.0      # 到该位置开始减速试探
FAST_MM_S = 50.0       # 阶段A 逼近速度 (≈0.4转/s, 低速安全)
SLOW_MM_S = 10.0       # 阶段B 试探速度
STALL_WIN = 2.0        # 停滞判定窗口 (s)
STALL_MM = 0.5         # 窗口内位移 < 该值(m) 视为撞端停滞
SL_MIN, SL_MAX = 0.0, 2200.0   # 软限位兜底(负向即原点, 本探针只走正向)


def run_probe(rail):
    """PV 下从当前点正向推进直到撞端/报警. 返回 (原因, 最大位置mm)."""
    rail._wr(0x60FF, round(FAST_MM_S * UNITS_PER_MM), 0, '<i')
    slow_started = False
    ref = ref_t = max_mm = None
    while True:
        rail.tick()
        if rail.has_alarm():                       # 撞端后跟随误差报警
            rail._wr(0x60FF, 0, 0, '<i')
            return 'alarm', max_mm
        mm = rail.get_position_mm()
        max_mm = mm if max_mm is None else max(max_mm, mm)
        if not slow_started and mm >= DECEL_MM:    # 接近边界降速
            rail._wr(0x60FF, round(SLOW_MM_S * UNITS_PER_MM), 0, '<i')
            slow_started = True
            print(f'  位置 {mm:.1f}mm, 接近边界 -> 降速 {SLOW_MM_S}mm/s 试探')
            ref = ref_t = None
        now = time.perf_counter()                  # 停滞检测
        if ref is None:
            ref, ref_t = mm, now
        elif now - ref_t >= STALL_WIN:
            if abs(mm - ref) < STALL_MM:           # 命令在跑但位置不动 = 撞端
                rail._wr(0x60FF, 0, 0, '<i')
                return 'stall', max_mm
            ref, ref_t = mm, now
        time.sleep(0.001)


def main():
    # 1) 起点检查: 应在原点附近
    with L3ECRail() as r:
        cur = r.get_position_mm()
        print(f'起点位置: {cur:.2f} mm, 报警 {r.get_alarm():04X}')
        if abs(cur) > 10.0:
            print(f'  偏离原点 {cur:.1f}mm, 先低速回原点...')
            r.go_to_origin(speed=50.0, timeout=120)

    # 2) 正向探测
    with L3ECRail() as r:
        r.set_soft_limits(SL_MIN, SL_MAX)
        print(f'软限位兜底: {SL_MIN} ~ {SL_MAX} mm')
        r.enable(mode=3)                           # PV 速度模式
        print(f'正向推进: {FAST_MM_S}mm/s -> 降速 {SLOW_MM_S}mm/s 试探撞端...')
        reason, max_mm = run_probe(r)
        alarm = r.get_alarm()
        print(f'=== 探测结束: {reason}, 撞端前最大位置 = {max_mm:.2f} mm ===')
        if alarm:
            print(f'    撞端后驱动报警 {alarm:04X}, 执行故障复位')
            r.fault_reset()
        r.disable()

    # 3) 结果处理 (先不收紧软限位: 当前位置在 2019mm 超出窄限位, 驱动器会拒绝 PP 定位)
    with L3ECRail() as r:
        if max_mm is None:
            print('!! 未获取到有效位置, 中止')
            return
        if max_mm >= SL_MAX - 5.0:
            print(f'!! 到达 {max_mm:.1f}mm 是软限位 {SL_MAX}mm 兜住的, 机械边界可能更远, 未实测到真边界!')
            return
        print(f'真实机械边界 ≈ {max_mm:.2f} mm')

    # 4) 低速回原点 (软限位仍为探针时的宽限位 [0,2200], 保证 PP 可执行)
    with L3ECRail() as r:
        r.set_soft_limits(SL_MIN, SL_MAX)
        print('低速回原点...')
        r.go_to_origin(speed=50.0, timeout=180)

    # 5) 回到原点后再收紧软限位 (边界留 5mm 余量), 独立连接验证
    with L3ECRail() as r:
        final_hi = max_mm - 5.0
        r.set_soft_limits(0.0, final_hi)
        print(f'软限位已设为 [0, {final_hi:.2f}] mm (边界留 5mm 余量)')
        print(f'回到原点: {r.get_position_mm():.2f} mm, 报警 {r.get_alarm():04X}')


if __name__ == '__main__':
    main()
