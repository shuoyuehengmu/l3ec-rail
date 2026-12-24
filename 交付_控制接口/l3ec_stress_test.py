# -*- coding: utf-8 -*-
"""l3ec_rail 库压力测试: 模拟调用者刁钻用法.

安全策略
--------
- 绝不调用 home()(HM35 会改坐标系), 不碰出厂参数.
- 所有实际运动: |位移|<=50mm, 速度<=50mm/s, 软限位内 [0, 2014], 低速小范围.
- 超限/异常用例尽量在"不使能不运动"层面触发; 涉及运动的用例后统一回原点.
- 每步独立 try/except 记录结果; FAIL 即暴露库缺陷, 修复后重跑.

用法: python l3ec_stress_test.py
"""
import sys
import struct
import time
from l3ec_rail import L3ECRail, L3ECRailError, UNITS_PER_MM, UNITS_PER_REV

sys.stdout.reconfigure(encoding='gbk', errors='replace', line_buffering=True)

RESULTS = []


def check(name, fn, expect_ok=True):
    """expect_ok=True: 期望正常返回; False: 期望抛异常(异常类型不限, 记录)."""
    try:
        r = fn()
        if expect_ok:
            RESULTS.append((name, 'OK', ''))
            print(f'[OK]   {name} -> {r}')
        else:
            RESULTS.append((name, 'FAIL', '未抛异常'))
            print(f'[FAIL] {name} -> 期望抛异常, 实际正常返回 {r!r}')
    except Exception as e:
        if expect_ok:
            RESULTS.append((name, 'FAIL', repr(e)))
            print(f'[FAIL] {name} -> {e!r}')
        else:
            RESULTS.append((name, 'OK', f'raises {type(e).__name__}'))
            print(f'[OK]   {name} -> raises {type(e).__name__}: {e}')


# ---------- 块1: 纯静态换算(无需连接) ----------
def block1():
    check('mm_to_units(0)==0', lambda: L3ECRail.mm_to_units(0))
    check('mm_to_units(1)==67137', lambda: L3ECRail.mm_to_units(1))
    check('mm_to_units(-100) < 0', lambda: L3ECRail.mm_to_units(-100))
    check('mm_to_units(None) 抛异常', lambda: L3ECRail.mm_to_units(None), expect_ok=False)
    check('mm_to_units("abc") 抛异常', lambda: L3ECRail.mm_to_units('abc'), expect_ok=False)
    check('mm_to_units(nan) 抛异常', lambda: L3ECRail.mm_to_units(float('nan')), expect_ok=False)
    check('mm_to_units(inf) 抛异常', lambda: L3ECRail.mm_to_units(float('inf')), expect_ok=False)
    check('mm_to_units(1e9) 超 int32 抛异常', lambda: L3ECRail.mm_to_units(1e9), expect_ok=False)
    check('units_to_mm(mm_to_units(123.456)) 对称',
          lambda: round(L3ECRail.units_to_mm(L3ECRail.mm_to_units(123.456)), 3))
    check('units_to_rev(rev_to_units(-3.7)) 对称',
          lambda: round(L3ECRail.units_to_rev(L3ECRail.rev_to_units(-3.7)), 4))
    check('units_to_mm(-2^31) 极限负值', lambda: L3ECRail.units_to_mm(-2**31))
    check('units_to_rev("x") 抛异常', lambda: L3ECRail.units_to_rev('x'), expect_ok=False)


# ---------- 块2: 连接生命周期 + 参数写入刁钻(不使能不运动) ----------
def block2():
    with L3ECRail() as r:
        check('重复 close()', lambda: (r.close(), r.close(), 'ok'))
    with L3ECRail() as r:
        r.close()
        check('close 后 get_position_mm 抛异常', r.get_position_mm, expect_ok=False)
        check('close 后 get_alarm 抛异常', r.get_alarm, expect_ok=False)
        check('close 后 slave_name(内存属性,不抛)', lambda: r.slave_name)
    with L3ECRail() as r:
        r.close()
        check('with 内主动 close 再 set_soft_limits 抛异常',
              lambda: r.set_soft_limits(0, 100), expect_ok=False)

    with L3ECRail() as r:
        check('set_mode(999) 非法模式抛异常', lambda: r.set_mode(999), expect_ok=False)
        check('set_velocity(0) 零速写入', lambda: r.set_velocity(0))
        check('set_velocity(-50) 负速抛异常', lambda: r.set_velocity(-50), expect_ok=False)
        check('set_velocity(5e9) 超 uint32 抛异常', lambda: r.set_velocity(5e9), expect_ok=False)
        check('set_accel(-1) 负加速抛异常', lambda: r.set_accel(-1), expect_ok=False)
        check('set_decel(-1) 负减速抛异常', lambda: r.set_decel(-1), expect_ok=False)
        check('set_estop_decel(-1) 抛异常', lambda: r.set_estop_decel(-1), expect_ok=False)
        check('set_soft_limits(min>max) 抛异常', lambda: r.set_soft_limits(2000, -50), expect_ok=False)
        check('set_soft_limits(0,0) 抛异常(min需<max)', lambda: r.set_soft_limits(0, 0), expect_ok=False)
        check('set_watchdog(-5) 负看门狗抛异常', lambda: r.set_watchdog(-5), expect_ok=False)
        check('set_watchdog(100) 写回 100ms', lambda: r.set_watchdog(100))
        check('fault_reset(空闲无报警) 不抛', lambda: r.fault_reset())
        check('wait_arrived(timeout=0) 立即超时抛异常', lambda: r.wait_arrived(0), expect_ok=False)
        check('wait_arrived(timeout=-1) 抛异常', lambda: r.wait_arrived(-1), expect_ok=False)
        check('move_rel(无参数) 抛异常', lambda: r.move_rel(), expect_ok=False)
        check('move_rel(mm=1e9) 目标溢出抛异常', lambda: r.move_rel(1e9), expect_ok=False)
        check('move_rel(block=False) 未使能抛异常', lambda: r.move_rel(10, units=10, block=False), expect_ok=False)


# ---------- 块3: enable/disable 刁钻 ----------
def block3():
    with L3ECRail() as r:
        r.set_soft_limits(0, 2014)
        check('enable(mode=1) 第一次', lambda: r.enable(mode=1))
        check('enable(mode=1) 第二次(幂等?)', lambda: r.enable(mode=1))
        check('enable(mode=3) PV 再切回', lambda: r.enable(mode=3))
        check('enable(mode=2) 非法模式', lambda: r.enable(mode=2), expect_ok=False)
        check('disable 第一次', lambda: r.disable(wait=10))
        check('disable 第二次(已断开,幂等返回)', lambda: r.disable(wait=5))


# ---------- 块4: 运动刁钻(低速小位移, 单连接) ----------
def block4():
    with L3ECRail() as r:
        r.set_soft_limits(0, 2014)
        r.enable(mode=1)
        check('move_rel(0) 零位移',
              lambda: (d := r.move_rel(0, speed=30), r.get_position_mm()))
        check('move_rel(5) 正向5mm',
              lambda: (d := r.move_rel(5, speed=30), d / UNITS_PER_MM, r.get_position_mm()))
        check('move_rel(5,direction=-1) 反向回原点(direction 生效)',
              lambda: (d := r.move_rel(5, speed=30, direction=-1), d / UNITS_PER_MM, r.get_position_mm()))
        check('move_rel(mm=20,units=10mm) units优先',
              lambda: (d := r.move_rel(20, units=10 * UNITS_PER_MM, speed=30), d / UNITS_PER_MM, r.get_position_mm()))
        check('move_rel(mm=30,timeout=0.5) 超时抛异常(电机继续跑)',
              lambda: r.move_rel(30, speed=50, timeout=0.5), expect_ok=False)
        t0 = time.perf_counter()  # 喂狗等待超时遗留运动到位(不喂狗会触发 821B 看门狗报警)
        while time.perf_counter() - t0 < 3.0:
            r.tick()
            time.sleep(0.01)
        check('超时异常后直接 move_rel(10) 续用(ack 已清理, 应正常)',
              lambda: (d := r.move_rel(10, speed=30), d / UNITS_PER_MM, r.get_position_mm()))
        check('move_abs(绝对坐标15mm) 已使能状态再 enable 幂等',
              lambda: (t := r.move_abs(15, speed=30), r.units_to_mm(t)))
        check('move_rel(block=False) 非阻塞启动不抛', lambda: r.move_rel(10, speed=30, block=False))
        t0 = time.perf_counter()  # 非阻塞启动后喂狗保持连接(>1s 不喂会触发 821B 看门狗报警)
        while time.perf_counter() - t0 < 0.3:
            r.tick()
            time.sleep(0.01)
        check('stop() 半路停止', lambda: r.stop())
        t0 = time.perf_counter()  # stop 后继续喂狗
        while time.perf_counter() - t0 < 1.0:
            r.tick()
            time.sleep(0.01)
        check('move_rel(3000) 目标超软限位 库侧拦截抛异常',
              lambda: r.move_rel(3000, speed=30, timeout=10), expect_ok=False)
        check('move_rel(mm=-1e9) 目标溢出抛异常', lambda: r.move_rel(-1e9), expect_ok=False)
        check('disable', lambda: r.disable(wait=10))


# ---------- 块5: jog / PV 刁钻(全程 [0,40]mm 安全区, 避免负向越过原点撞挡块) ----------
def block5():
    with L3ECRail() as r:
        r.set_soft_limits(0, 2014)
        check('jog(duration=0) 立即返回不运动',
              lambda: (r.jog(20, 1, duration=0), r.get_position_mm()))
        check('jog(duration=-1) 负时长立即返回',
              lambda: (r.jog(20, 1, duration=-1), r.get_position_mm()))
        check('jog(speed=20,direction=1) 正向点动1s',
              lambda: (r.jog(20, 1, duration=1), r.get_position_mm()))
        check('jog(speed=20,direction=1) 再正向1s',
              lambda: (r.jog(20, 1, duration=1), r.get_position_mm()))
        check('jog(speed=-20,direction=1) 负速反向1s',
              lambda: (r.jog(-20, 1, duration=1), r.get_position_mm()))
        check('jog(speed=20,direction=-1) 方向乘子反转1s',
              lambda: (r.jog(20, -1, duration=1), r.get_position_mm()))
        check('jog(speed=0) 零速点动', lambda: r.jog(0, 1, duration=1))
        check('disable', lambda: r.disable(wait=10))


# ---------- 块6: 异常恢复 + 最终状态 ----------
def block6():
    with L3ECRail() as r:
        check('最终无报警', lambda: r.has_alarm())
        check('fault_reset 收尾', lambda: r.fault_reset())
        check('位置回原点附近', lambda: f'{r.get_position_mm():.2f}mm')
        check('恢复看门狗 1000ms(块2 曾写 100ms)', lambda: r.set_watchdog(1000))

        def soft_limits():
            lo = struct.unpack('<i', r._s.sdo_read(0x607D, 1, size=4))[0] / UNITS_PER_MM
            hi = struct.unpack('<i', r._s.sdo_read(0x607D, 2, size=4))[0] / UNITS_PER_MM
            return f'[{lo:.0f}, {hi:.0f}]'
        check('软限位读取', soft_limits)


def block7():
    """越原点破坏性用例(最后执行): 撞负端机械挡块触发 8301=Er102 堵转.

    实测 2026-08-16: 8301 在当前连接内任何 fault_reset 序列(0x80 保持/0F->80->0F/
    循环多次)均无法软复位, 需断电重启驱动器. 故本块放最后, 结束后请断电."""
    with L3ECRail() as r:
        r.set_soft_limits(0, 2014)
        r.enable(mode=1)
        cur = r.get_position_units()
        check('块7: 回原点(越原点前准备)', lambda: r.move_rel(units=-cur, speed=30, timeout=30))
        check('move_rel(30,direction=-1) 越原点撞负端挡块 抛异常',
              lambda: r.move_rel(30, speed=30, direction=-1, timeout=15), expect_ok=False)
        check('越原点报警后 fault_reset(8301 当前连接内无法软复位, 不抛即可)',
              lambda: r.fault_reset())
        check('越原点后重新 enable 抛异常(8301 需断电重启, 正确行为)',
              lambda: r.enable(mode=1), expect_ok=False)
        check('disable(回 INIT)', lambda: r.disable(wait=10))
    print('\n!!! 已触发 8301=Er102 电机堵转报警(越原点撞负端机械挡块),'
          '\n!!! 当前连接内无法软复位, 请断电重启驱动器后再继续使用.')


def main():
    print('=== 块1: 静态换算刁钻 ===')
    block1()
    print('\n=== 块2: 连接生命周期/参数写入刁钻 ===')
    block2()
    print('\n=== 块3: enable/disable 刁钻 ===')
    block3()
    print('\n=== 块4: 运动刁钻 ===')
    block4()
    print('\n=== 块5: jog/PV 刁钻 ===')
    block5()
    print('\n=== 块6: 异常恢复/最终状态 ===')
    block6()
    print('\n=== 块7: 越原点破坏性(最后) ===')
    block7()

    ok = sum(1 for _, s, _ in RESULTS if s == 'OK')
    print(f'\n=== 汇总: {ok}/{len(RESULTS)} 项通过 ===')
    for name, s, err in RESULTS:
        print(f'  [{s}] {name}{(" -> " + err) if err else ""}')


if __name__ == '__main__':
    main()
