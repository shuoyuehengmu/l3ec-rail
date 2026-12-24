# -*- coding: utf-8 -*-
"""L3EC 库 smoke 测试 v2: 逐一检测库函数(安全优先).

安全策略: 软限位 -50~2005mm, 运动距离小(≤50mm), 速度 ≤80mm/s,
每步独立 try/except 记录结果, 全部测完回到原点.
disable() 会关闭连接, 因此每个"一次性动作"用独立连接块.

注: home(method=35) 会把当前位置记为 0, 改变已标定坐标系, 本测试跳过.
"""
import sys
import time

sys.stdout.reconfigure(encoding='gbk', errors='replace')
from l3ec_rail import L3ECRail

RESULTS = []


def check(name, fn):
    try:
        r = fn()
        RESULTS.append((name, 'OK', ''))
        print(f'[OK]   {name} -> {r}')
    except Exception as e:
        RESULTS.append((name, 'FAIL', repr(e)))
        print(f'[FAIL] {name} -> {e!r}')


# ---------- 块1: 只读 + 换算 + 参数 + 连续运动 ----------
def block1():
    with L3ECRail() as rail:
        check('slave_name', lambda: rail.slave_name)
        check('is_preop', lambda: rail.is_preop)
        check('has_alarm', lambda: rail.has_alarm())
        check('get_alarm', lambda: f'{rail.get_alarm():04X}')
        check('get_position_units', rail.get_position_units)
        check('get_position_mm', rail.get_position_mm)
        check('get_position_rev', rail.get_position_rev)
        check('get_encoder_position', rail.get_encoder_position)
        check('get_statusword', lambda: f'{rail.get_statusword():04X}')
        check('get_status', rail.get_status)

        check('mm_to_units(100)', lambda: rail.mm_to_units(100))
        check('units_to_mm(6713700)', lambda: rail.units_to_mm(6713700))
        check('rev_to_units(1)', lambda: rail.rev_to_units(1))
        check('units_to_rev(8388608)', lambda: rail.units_to_rev(8388608))

        check('set_velocity(50)', lambda: rail.set_velocity(50))
        check('set_accel(124)', lambda: rail.set_accel(124))
        check('set_decel(124)', lambda: rail.set_decel(124))
        check('set_estop_decel(500)', lambda: rail.set_estop_decel(500))
        check('set_soft_limits(-50,2005)', lambda: rail.set_soft_limits(-50, 2005))
        check('set_watchdog(1000)', lambda: rail.set_watchdog(1000))
        check('set_mode(1)+get_mode',
              lambda: (rail.set_mode(1), rail.get_mode()))

        check('enable(mode=1)', lambda: rail.enable(mode=1))

        def move_seq():
            # 从原点附近出发, 全程正方向区间(0~50mm), 不越过原点
            a = rail.move_rel(50.0, speed=50, acc=124)     # 0→50mm
            b = rail.move_rel(-25.0, speed=50)             # 50→25mm
            c = rail.move_rel(25.0, speed=50)              # 25→50mm
            d = rail.move_rel(-25.0, speed=50)             # 50→25mm
            return (round(a/67137, 2), round(b/67137, 2),
                    round(c/67137, 2), round(d/67137, 2))
        check('move_rel 连续4段(+50,-25,+25,-25)', move_seq)

        def wait_test():
            rail.move_rel(25.0, speed=50, block=False)     # 25→50mm 非阻塞启动
            return rail.wait_arrived(timeout=10)            # 运动中等待到位
        check('wait_arrived(运动中等待到位)', wait_test)
        check('disable', lambda: rail.disable(wait=15))


# ---------- 块2: stop(半路停止) ----------
def block2():
    with L3ECRail() as rail:
        rail.set_soft_limits(-50, 2005)

        def stop_test():
            rail.enable(mode=1)
            rail.move_rel(200.0, speed=80, acc=124, block=False)
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < 0.5:   # 期间喂狗防 Er81B
                rail.tick()
                time.sleep(0.001)
            rail.stop()
            time.sleep(0.3)
            return '已发出 stop(半路停止)'
        check('move_rel(block=False)+tick+stop', stop_test)
        check('disable', lambda: rail.disable(wait=15))


# ---------- 块3: jog 点动 ----------
def block3():
    with L3ECRail() as rail:
        rail.set_soft_limits(-50, 2005)
        check('jog(+20mm/s, 3s)', lambda: rail.jog(20.0, 1, duration=3))
        check('jog(-20mm/s, 3s)', lambda: rail.jog(20.0, -1, duration=3))
        check('disable', lambda: rail.disable(wait=15))


# ---------- 块4: move_abs 绝对定位 ----------
def block4():
    with L3ECRail() as rail:
        rail.set_soft_limits(-50, 2005)
        check('move_abs(+50mm)', lambda: f"target={rail.move_abs(50.0, speed=50)/67137:.2f}mm")
        check('disable', lambda: rail.disable(wait=15))


# ---------- 块5: 回原点 ----------
def block5():
    with L3ECRail() as rail:
        check('go_to_origin', lambda: f"moved={rail.go_to_origin(speed=50)/67137:.2f}mm")


# ---------- 块6: estop 急停 ----------
def block6():
    with L3ECRail() as rail:
        rail.set_soft_limits(-50, 2005)

        def estop_test():
            rail.enable(mode=1)
            rail.move_rel(200.0, speed=80, acc=124, block=False)
            time.sleep(0.3)          # 运动中急停(0.3s < 看门狗 1s)
            rail.estop()
            return '急停已发出并断使能'
        check('estop(运动中)', estop_test)


# ---------- 块7: fault_reset ----------
def block7():
    with L3ECRail() as rail:
        check('has_alarm', lambda: rail.has_alarm())
        check('fault_reset', lambda: rail.fault_reset())
        check('has_alarm(复位后)', lambda: rail.has_alarm())


def main():
    print('=== 块1: 只读/换算/参数/连续运动 ===')
    block1()
    print('\n=== 块2: stop ===')
    block2()
    print('\n=== 块3: jog ===')
    block3()
    print('\n=== 块4: move_abs ===')
    block4()
    print('\n=== 块5: 回原点 ===')
    block5()
    print('\n=== 块6: estop ===')
    block6()
    print('\n=== 块7: fault_reset ===')
    block7()

    ok = sum(1 for _, s, _ in RESULTS if s == 'OK')
    print(f'\n=== 汇总: {ok}/{len(RESULTS)} 项通过 ===')
    for name, s, err in RESULTS:
        print(f'  [{s}] {name}{(" -> " + err) if err else ""}')
    if ok < len(RESULTS):
        sys.exit(1)


if __name__ == '__main__':
    main()
