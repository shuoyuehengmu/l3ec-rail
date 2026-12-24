# -*- coding: utf-8 -*-
"""试运行: 左右幅度 50cm 往复(以当前位置为中心 ±250mm)."""
import sys
sys.stdout.reconfigure(encoding='gbk', errors='replace', line_buffering=True)
from l3ec_rail import L3ECRail

LO, HI = -50, 2014      # 软限位
AMP = 250               # 半幅 → 总幅 500mm

with L3ECRail() as r:
    r.set_soft_limits(LO, HI)
    cur = r.get_position_mm()
    center = max(LO + AMP + 10, min(HI - AMP - 10, cur))   # 防止区间越界
    start, end = center - AMP, center + AMP
    print(f'当前位置 {cur:.1f}mm, 往复区间 [{start:.0f}, {end:.0f}]mm (总幅 {AMP*2}mm)')
    n = r.reciprocate(start, end)   # 不传参: times=P06.22, speed=P06.04=124rpm, acc=P06.25=3000
    print(f'往复完成 {n} 次, 停点 {r.get_position_mm():.2f}mm')
    r.disable(wait=15)
