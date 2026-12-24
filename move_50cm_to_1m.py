# -*- coding: utf-8 -*-
"""从 500mm(50cm) 起点运动到 1000mm(1m) 终点.

- 无论当前位置在哪, 先增量定位到 500mm, 再 +500mm 走到 1000mm.
- 软限位 [-50, 2014]mm 覆盖本行程; 速度 50mm/s; 安全保护: 启动查报警.
- 注: 本库 move_rel 是增量语义, 目标绝对坐标 = 当前位置 + 增量.
"""
import sys

sys.stdout.reconfigure(encoding='gbk', errors='replace')
from l3ec_rail import L3ECRail

START_MM = 500.0    # 起点 50cm
END_MM = 1000.0     # 终点 1m
SPEED = 50.0        # mm/s
EPS = 0.1           # 起点容差 mm


def main():
    with L3ECRail() as rail:
        if rail.has_alarm():
            print(f'!! 检测到报警 603F={rail.get_alarm():04X}, 请先处理(8301 需断电重启)')
            raise SystemExit(1)

        rail.set_soft_limits(-50, 2014)
        rail.set_velocity(SPEED)
        rail.enable(mode=1)

        # 1) 定位到起点 500mm(若已在起点则跳过)
        cur = rail.get_position_mm()
        if abs(cur - START_MM) > EPS:
            print(f'当前位置 {cur:.2f}mm -> 先定位到起点 {START_MM}mm')
            rail.move_rel(START_MM - cur)
        print(f'起点: {rail.get_position_mm():.3f} mm')

        # 2) 运动到 1m
        rail.move_rel(END_MM - START_MM)
        print(f'终点: {rail.get_position_mm():.3f} mm (目标 {END_MM}mm)')

        rail.disable()
        print('完成, 已断使能')


if __name__ == '__main__':
    main()
