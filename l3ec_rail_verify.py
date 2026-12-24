# -*- coding: utf-8 -*-
"""l3ec_rail 库功能验证: 连接→读位置→enable→move_rel(50mm)→disable→重连读位置对比位移.

分三段独立连接: 位置读取都在 PREOP 下进行(PREOP 读位置最可靠), 运动段单独使能.
"""
import sys

sys.path.insert(0, r'c:\Users\asus\Desktop\滑轨')
from l3ec_rail import L3ECRail

DIST_MM = 50.0
VEL_MM_S = 12.0

with L3ECRail() as r0:
    p0 = r0.get_position_mm()
    print(f'[1] 初始位置: {p0:.4f} mm  报警={r0.get_alarm():04X}  状态={r0.get_statusword():04X}')

with L3ECRail() as r:
    r.enable()
    st = r.get_status()
    print(f'[2] 已使能 operation_enabled={st["operation_enabled"]} fault={st["fault"]}')
    r.move_rel(DIST_MM, speed=VEL_MM_S, direction=1)
    print(f'[2] move_rel({DIST_MM}mm) 完成, 状态={r.get_statusword():04X}')

with L3ECRail() as r1:
    p1 = r1.get_position_mm()
    print(f'[3] 运动后位置: {p1:.4f} mm')
    print(f'[3] 实际位移: {p1 - p0:.4f} mm (目标 {DIST_MM} mm)')

print('验证完成')
