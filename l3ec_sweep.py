# -*- coding: utf-8 -*-
"""原点 ↔ 末端 全行程往返(2000mm), 速度 0.2转/s 的 2~3 倍.

- 速度: 5.6 转/s ≈ 695mm/s(0.2 转/s 的 28 倍, 极限安全速度测试), 加速 2 转/s².
- 安全: 软限位 [-50mm, 2005mm], 末端仅留 5mm 余量(上位机 -0.0006r 即末端附近).
- 每段运动后断开重连(PREOP)读实际位置, 验证真实位移.
- 用法: python l3ec_sweep.py [往返趟数, 默认 1]
"""
import sys
import time
from l3ec_rail import L3ECRail, UNITS_PER_MM, UNITS_PER_REV

sys.stdout.reconfigure(encoding='gbk', errors='replace', line_buffering=True)

SPEED_REV = 5.6               # 转/s (极限测试: 2.8 的 2 倍)
LEAD = 124.0                  # 导程 mm/转 (实测反推)
SPEED_MM_S = SPEED_REV * LEAD  # ≈ 695 mm/s
ACC_REV = 2.0                 # 2 转/s²
ACC_MM_S2 = ACC_REV * LEAD    # ≈ 248 mm/s²
SWEEP_MM = 2000.0             # 全行程
CYCLES = int(sys.argv[1]) if len(sys.argv) > 1 else 1


def read_pos(tag):
    """独立连接(PREOP)读实际位置, 可靠."""
    with L3ECRail() as r:
        u = r.get_position_units()
        mm = r.units_to_mm(u)
        print(f'  [{tag}] 位置 = {u} 单位 ({mm:.2f} mm, {r.units_to_rev(u):.3f} r)  报警 {r.get_alarm():04X}')
        return mm


print(f'全行程 {SWEEP_MM}mm 往返, 速度 {SPEED_REV} 转/s ≈ {SPEED_MM_S:.1f}mm/s, 共 {CYCLES} 趟')
pos = read_pos('起始')
if abs(pos) > 5.0:
    print(f'  起始偏离原点 {pos:.1f}mm, 先回原点...')
    with L3ECRail() as r:
        r.go_to_origin(speed=SPEED_MM_S, timeout=120)
    read_pos('归零后')

for i in range(1, CYCLES + 1):
    print(f'--- 第 {i} 趟 ---')
    # 原点 → 末端
    with L3ECRail() as r:
        r.set_soft_limits(-50.0, SWEEP_MM + 5.0)
        print(f'  软限位: -50 ~ {SWEEP_MM+5.0:.0f} mm  607Fh 最大速度上限 = '
              f'{r._rd(0x607F, 0, "<I")} 单位/s ({r._rd(0x607F, 0, "<I")/UNITS_PER_REV:.2f} 转/s)')
        t0 = time.perf_counter()
        r.enable()
        d = r.move_rel(mm=SWEEP_MM, speed=SPEED_MM_S, acc=ACC_MM_S2,
                       direction=1, block=True, timeout=120)
        dt = time.perf_counter() - t0
        print(f'  原点→末端: 指令 +{d/UNITS_PER_MM:.1f}mm, 耗时 {dt:.1f}s '
              f'(平均 {SWEEP_MM/dt:.1f}mm/s)')
        r.disable()
    read_pos('末端')

    # 末端 → 原点
    with L3ECRail() as r:
        t0 = time.perf_counter()
        r.enable()
        d = r.move_rel(mm=-SWEEP_MM, speed=SPEED_MM_S, acc=ACC_MM_S2,
                       direction=1, block=True, timeout=120)
        dt = time.perf_counter() - t0
        print(f'  末端→原点: 指令 {d/UNITS_PER_MM:.1f}mm, 耗时 {dt:.1f}s')
        r.disable()
    read_pos('回到原点')

print('完成')
