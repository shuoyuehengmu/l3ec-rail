# -*- coding: utf-8 -*-
"""L3EC 导轨控制库 - 交付示例.

面向控制工程师的典型用法演示:
1. 连接并只读读取当前位置
2. 设置软限位(安全)
3. 使能后做相对定位运动(正向/反向)
4. 移回原点并断开

用法: python example.py [目标mm, 默认100]
"""
import sys
from l3ec_rail import L3ECRail

sys.stdout.reconfigure(encoding='gbk', errors='replace')

TARGET_MM = float(sys.argv[1]) if len(sys.argv) > 1 else 100.0
SPEED = 50.0      # mm/s
ACC = 124.0       # mm/s² (1转/s²)


def main():
    with L3ECRail() as rail:
        print(f'从站: {rail.slave_name}')
        print(f'当前位置: {rail.get_position_mm():.2f} mm '
              f'({rail.get_position_units()} 单位, {rail.get_position_rev():.3f} 转)')
        print(f'报警: {rail.get_alarm():04X}')

        # 安全: 每次运动前显式设软限位(边界实测 [-50, 2014]mm, 边界留 5mm 余量)
        rail.set_soft_limits(-50.0, 2014.0)
        print(f'软限位: -50 ~ 2014 mm')

        # 使能 + 正向相对定位(运动完成后仍在 OP, 位置用返回值计算)
        start_units = rail.get_position_units()
        rail.enable()
        d1 = rail.move_rel(TARGET_MM, speed=SPEED, acc=ACC, direction=1)
        print(f'已正向运动 {d1/67137:.1f} mm, 预计位置 {(start_units+d1)/67137:.2f} mm')

        # 反向回到起始
        d2 = rail.move_rel(-TARGET_MM, speed=SPEED)
        print(f'已反向运动 {d2/67137:.1f} mm, 预计回到 {start_units/67137:.2f} mm')

        # 回原点并断开(go_to_origin 完成后会自动断使能回 INIT)
        moved = rail.go_to_origin(speed=SPEED)
        print(f'已回原点(移动 {moved/67137:.2f} mm), 连接已断开')
        print('示例完成')


if __name__ == '__main__':
    main()
