# L3EC 导轨运动控制库 — 交付说明

> 交付方：嵌入式（EtherCAT / 电机驱动）
> 接收方：控制（上层运动逻辑）
> 版本：v1.2 · 2026-08-16

本包提供雷赛 L3EC-400 伺服 + 滚珠丝杆直线模组的 Python 运动控制接口，基于 EtherCAT / CoE / CiA402，控制工程师只需调用库函数即可完成位置读取、速度设定与点位运动，无需接触总线细节。

> 本目录为交付副本；更完整的调试/排查细节见随附 **`L3EC_经验集.md`** 与 **`导轨硬件同步.md`**。

---

## 1. 硬件与总线

| 项目 | 说明 |
|---|---|
| 驱动器 | 雷赛 L3EC-400（仅 EtherCAT 总线） |
| 执行机构 | 滚珠丝杆直线模组，全行程约 2000 mm |
| 通信 | EtherCAT 单从站，CoE（CANopen over EtherCAT）/ CiA402 |
| 主机 | Windows PC，有线网卡直连（千兆，驱动库自动选择） |
| 依赖 | `pysoem 1.1.13`（raw socket 通信，不依赖网卡厂商驱动） |
| 网络协议 | 控制字 / 参数全部走 SDO（该从站 PDO 通路已验证不通，SDO 是唯一可用路径） |

**网卡要求**：必须使用有线以太网（程序自动排除 Wi-Fi / 虚拟网卡 / 蓝牙）。

---

## 2. 坐标系统（重要，请先阅读）

| 概念 | 值 |
|---|---|
| 机械零点（原点） | `6064h = 0`（HM 回零方法 35 设置；上位机显示 **-16.1566 r**） |
| 末端 | **真实机械边界 ≈ +2019 mm**（2026-08-16 探针实测），= 134,274,000 指令单位 |
| 安全软限位 | **[-50, 2014] mm**（边界留 5 mm 余量，`set_soft_limits` 默认建议值） |
| 正方向 | **6064h 增大方向 = 从原点走向末端** |
| 负方向 | 从末端走向原点；**越过原点（负绝对坐标）会撞负端机械挡块** |

> ⚠️ 上位机软件显示的是"转数坐标"（-16.1566 r ~ -0.0006 r），其数值变化方向与 6064h 相反，请勿混淆。

### 单位与标定（已实测标定，勿随意修改）

- **67137 指令单位 = 1 mm**（三次实测合并最小二乘拟合，误差 ±0.1 mm 级）
- 1 转 = **8,388,608** 指令单位（电子齿轮 6092-01 默认）
- 编码器分辨率 = 131,072 计数/转（608F-01）
- 丝杆导程 ≈ **124 mm/转**（由零点→末端 16.156 转 = 2 m 反推，非标称值）

换算公式：

```
位置mm     = 位置单位 / 67137
位置单位   = 位置mm × 67137
位置转数   = 位置单位 / 8388608
编码器计数 = 位置转数 × 131072（读 6063h 即得）
```

---

## 3. CiA402 控制对象速查

| 对象 | 名称 | 说明 |
|---|---|---|
| 6040h | 控制字 | 使能：`0x0006→0x0007→0x000F`；PP 相对新目标：`0x005F`；绝对：`0x001F`；清触发：`0x000F` |
| 6041h | 状态字 | bit3 故障；bit10 到位（target reached）；bit12 PP 目标已接收 |
| 6060h / 6061h | 操作模式 / 模式显示 | **该从站非标准 CiA402**：1 = PP（本库默认）、3 = PV、4 = PT、6 = HM |
| 6063h | 编码器实际位置 | 32 位有符号，计数 |
| 6064h | 位置实际值 | 32 位有符号，指令单位（本库所有 mm 换算的基准） |
| 607Ah | 目标位置 | 32 位有符号，指令单位 |
| 607Dh | 软限位 | 子索引 1 = 下限，2 = 上限（指令单位） |
| 6081h | 协议速度 | PP 运动速度（单位/秒），受 607Fh 限制 |
| 6083h / 6084h | 加速度 / 减速度 | 单位/秒² |
| 6085h | 急停减速度 | 仅急停用，**不是运动速度** |
| 607Fh | 最大速度 | 实测 838,860,800 单位/s = 100 转/s |
| 603Fh | 错误码 | 0 = 无报警；0x821B = PDI 看门狗超时（Er81B，重新连接可恢复）；0x8301 = Er102 电机堵转（需断电重启）；0x8304 = Er104 低速输出过载 |
| 6098h / 607Ch | 回零方法 / 偏移 | 方法 35 = 当前位置记 0（不动作） |

---

## 4. 库接口（函数清单）

```python
from l3ec_rail import L3ECRail
```

### 4.1 连接 / 生命周期
| 函数 | 说明 |
|---|---|
| `L3ECRail(adapter=None)` | 连接从站、进 PREOP、设看门狗、自动复位残留报警 |
| `close()` | 断使能并回 INIT（防 Er81B）、关闭网卡 |
| `with L3ECRail() as rail:` | 上下文管理，自动关闭 |
| `rail.slave_name` / `rail.is_preop` / `rail.is_op` | 从站名 / 状态 |

### 4.2 读取（只读，不动电机）
| 函数 | 说明 |
|---|---|
| `get_position_units()` | 位置实际值（指令单位，6064h） |
| `get_position_mm()` | 位置（mm） |
| `get_position_rev()` | 位置（转） |
| `get_encoder_position()` | 编码器计数（6063h） |
| `get_statusword()` | 原始状态字（6041h） |
| `get_status()` | 状态字解析 dict（到位 / 使能 / 报警 / 运动中…） |
| `get_alarm()` / `has_alarm()` | 错误码 603Fh / 是否报警 |

### 4.3 速度与加减速
| 函数 | 说明 |
|---|---|
| `set_velocity(mm_s)` | 设置协议速度 6081h（mm/s），运动前调用 |
| `set_accel(mm_s2)` / `set_decel(mm_s2)` | 加减速 |
| `set_estop_decel(mm_s2)` | 急停减速度 |
| `set_soft_limits(min_mm, max_mm)` | 软限位（mm），防撞机 |
| `set_watchdog(ms)` | 看门狗时间（默认 1000 ms） |
| `apply_config(cfg=None)` | **上位机试运行参数一键下发**（见下）。cfg 为 dict，键/单位与雷赛调试软件"位置JOG/参数总表"完全一致；cfg=None 按 `CONFIG_TEMPLATE` 默认值；只传部分键则只改这些键。**须在 PREOP(未使能)状态调用** |
| `set_jog_speed_rpm(rpm)` | P06.04 JOG试机指令速度（**r/min**） |
| `set_jog_acc_ms_per_1000rpm(ms)` | P06.25 试运行加减速时间（**ms/(1000rpm)**） |
| `set_jog_torque_pct(pct)` | P06.03 JOG试机指令转矩（**%**） |
| `set_recip_times(n)` | P06.22 试运行循环次数（**次**） |
| `set_recip_wait_ms(ms)` | P06.21 试运行等待时间（**ms**） |
| `set_inertia_ratio(pct)` | P00.04 惯量比（**%**，负载惯量/电机惯量×100） |
| `set_rigidity(v)` | P00.03 刚性（0~31） |

> **config 用法示例**（顶层只改这份 dict，单位与上位机完全相同，然后 `apply_config()`）：
> ```python
> from l3ec_rail import L3ECRail, CONFIG_TEMPLATE
> CFG = dict(CONFIG_TEMPLATE)
> CFG['jog_speed_rpm'] = 200        # 与上位机"JOG试机指令速度"同单位 r/min
> CFG['jog_acc_ms_per_1000rpm'] = 800  # 与上位机"试运行加减速时间"同单位
> CFG['inertia_ratio_pct'] = 1000   # 机械臂挂载后按真实惯量比填
> with L3ECRail() as r:
>     r.apply_config(CFG)           # 全部写入并生效(PREOP 状态调用)
> ```
> 其中 `CONFIG_TEMPLATE` 的默认值与上位机画面当前值一致（124 rpm / 1000 ms·1000rpm⁻¹ / 300% / 5 次 / 300 ms / 惯量 800% / 刚性 11）。参数对象映射见 `L3EC_经验集.md`。

### 4.4 运动（方向 + 距离）
| 函数 | 说明 |
|---|---|
| `move_rel(mm=..., units=..., speed=..., acc=..., dec=..., direction=+1/-1, block=True, timeout=120)` | **相对定位（最常用）**。距离给 mm 或 units；direction 决定方向；block=True 等到位返回 |
| `move_abs(mm=..., units=..., ...)` | 绝对定位（目标=当前+增量，**需未使能状态调用，内部自动使能**） |
| `jog(speed_mm_s=None, direction=1, duration=None, speed_rpm=None)` | PV 点动（**需未使能状态调用，内部自动使能**），可定时自停。速度二选一：mm/s 或 rpm（与上位机同单位） |
| `reciprocate(start_mm, end_mm, times=None, wait_ms=None, speed_rpm=None, acc_ms=None, timeout=120)` | **往复运动**（对应上位机"往复运动-定位起终点运行"）：先就位起点，再往返 `times` 次，段间停顿 `wait_ms`。参数不传则取驱动器当前 P06.22/P06.21/P06.04/P06.25 值，全程保持使能 |
| `stop()` | 停止当前运动（PP 取消目标 / PV 速度归零，保持使能） |
| `wait_arrived(timeout)` | 等待 PP 到位（bit10），期间自动喂狗 |
| `tick()` | 手动喂狗（1ms PDO）。`block=False` 或自定义循环时需周期调用，否则看门狗超时报警 |

### 4.5 状态机与回零
| 函数 | 说明 |
|---|---|
| `enable(mode=1)` | 进 OP 并按官方序列使能（默认 PP） |
| `disable(wait=15)` | 断使能并回 INIT |
| `estop()` | 急停 |
| `fault_reset()` | 故障复位（清报警） |
| `home(method=35, offset=0)` | 回零；方法 35 = 当前位置记 0（已验证） |
| `go_to_origin(speed=..., timeout=120)` | 移回原点 6064h=0 |

### 4.6 工具
`mm_to_units()` / `units_to_mm()` / `units_to_rev()` / `rev_to_units()`

**rpm 体系换算**（单位与上位机一致，便于把上位机参数直接搬进代码）：
- `rpm_to_units_s(rpm)` / `units_s_to_rpm(u)`：电机转速 ↔ PP 速度对象 6081h
- `rpm_to_mm_s(rpm)` / `mm_s_to_rpm(mm_s)`：电机转速 ↔ 工作台线速度（基于实测 67137 单位/mm）
- `ms_per_1000rpm_to_acc_units_s2(ms)` / `acc_units_s2_to_ms_per_1000rpm(a)`：上位机"加减速时间 ms/(1000rpm)" ↔ 加速度对象 6083h

---

## 5. 关键实现细节（控制细则）

1. **运动流程（PP 相对，标准确认时序）**
   `enable() → set_velocity() → 写 607Ah 目标 → 控制字 0x5F 触发 → 等驱动置 bit12(目标已接收) → 控制字 0x0F 清触发 → 等 bit10 到位 → 等 bit12 清零(保证下一次触发有效) → disable()`
   > 库已内置该时序（`_pp_wait_ack` / `_pp_wait_ack_clear`），支持同一使能期内连续多次 `move_rel`。若缺失此流程，连续第二次触发会被驱动忽略（实测发现并已修复）。

2. **读取限制**：pysoem 在 **OP 状态读 32 位对象会报错**，因此库设计为"默认停在 PREOP 读位置，只有运动时才进 OP"。**不要在运动过程中调用 `get_position_*()`**。

3. **看门狗**：OP 期间必须 1 ms PDO 喂狗（库内部已实现）。看门狗设 **1000 ms**——100 ms 过短会误报 **Er81B（0x821B，PDI 看门狗超时）**。

4. **Er81B 防护**：库已内置三重防护——自动 fault reset、断使能等待 15 s、回 INIT 重试。若控制层看到 0x821B，重新连接即可自动恢复。

5. **断电位置保留**：已实测，驱动断电重启后位置误差 ±0.001 mm（编码器位置由驱动保存），可放心断电。

6. **软限位**：`607Dh` 默认 ±10,000 单位（约 ±0.15 mm），远小于行程，**每次运动前请显式设置软限位**（建议 `set_soft_limits(-50, 2014)`），否则 PP 会被拦截。

7. **操作模式同步（重要，库已内置）**：该驱动写 6060h（目标模式）**不保证** 6061h（实际模式）同步，6061 可能残留上次会话值。库 `enable()` 会用"空 PP 触发"强制同步 6061（实测 3↔1 双向可靠），`move_rel` 另有 PP 模式守卫（6061≠1 直接抛错）。**控制层不要自行写 6060h**。

8. **两个静默陷阱（已由库拦截）**：
   - **PP 静默拒绝**：当前位置超出软限位时，驱动器应答 PP 目标（bit12 闪一下）后直接丢弃，不报警、位置不动。库在运动前用 `_check_target()` 拦截。
   - **PV 下 PP 假成功**：PV 模式（6061=3）写 PP 触发，bit12 置位、bit10=1、`wait_arrived` 瞬间返回，**但电机不动**。库在 `move_rel` 强制 PP 模式后才会触发。

9. **越原点撞挡块 = 堵转报警**：反向越过原点（负绝对坐标）会撞负端机械挡块，触发 **0x8301 = Er102 电机堵转**，**该报警无法软件复位，必须断电重启**。软限位下限 -50mm 已预留余量，正常调用不会被触发。

---

## 6. 安全注意事项

- **末端即机械极限**（约 2000 mm）。全行程运动务必先 `set_soft_limits()`（建议上限 ≤ 2005 mm）并留急停待命。
- 首次使用或对坐标有疑问时，先跑只读读取确认位置，再使能运动。
- 已验证速度档位：0.05 ~ 5.6 转/s（约 6 ~ 700 mm/s）；**5.6 转/s 全行程 2000 mm 往返 10 趟稳定**（重复精度 ±0.1 mm，回原点残差 ≤0.15 mm）。更高速度尚未验证，请自行评估机械冲击。
- 加速越快机械冲击越大；长行程高速运动建议加速 ≥ 2 转/s²，否则加速段占比过高到不了设定速度。

---

## 7. 快速开始

```python
from l3ec_rail import L3ECRail

with L3ECRail() as rail:                     # 连接 + PREOP
    print('当前位置:', rail.get_position_mm(), 'mm')   # 只读读取
    rail.set_soft_limits(-50, 2014)          # 设软限位(边界实测 [-50,2014]mm)
    rail.enable()                            # 使能(PP)
    rail.move_rel(500.0, speed=50.0, acc=124.0)  # 正向 500 mm, 50 mm/s
    rail.move_rel(-500.0, speed=50.0)        # 反向回原点
    rail.disable()                           # 断使能
```

全行程往返示例见 `l3ec_sweep.py`（`python l3ec_sweep.py N` 跑 N 趟）。

---

## 8. 给控制层的对接建议（请先读这一节）

### 8.1 本库支持 / 不支持（能力边界）

**支持**
| 能力 | 接口 |
|---|---|
| 点位运动（相对/绝对） | `move_rel()` / `move_abs()` |
| 点动 | `jog(speed, direction, duration)` |
| 停止 / 急停 / 回原点 | `stop()` / `estop()` / `go_to_origin()` |
| 位置 / 状态 / 报警只读 | `get_position_*()` / `get_status()` / `get_alarm()` |
| 运动参数设定 | `set_velocity/accel/decel/soft_limits/watchdog` |
| 使能 / 断使能 | `enable()` / `disable()`（内部自动完成 OP 切换与喂狗） |
| 同步阻塞等待到位 | `move_rel(block=True)`，超时抛异常但**电机继续跑** |
| 非阻塞启动 | `move_rel(block=False)` + `wait_arrived()` / `tick()` |
| 单位换算 / 上下文管理 | `mm_to_units()` 等 / `with L3ECRail():` |

**不支持（架构性限制，勿期待）**
- ❌ 实时插补 / 连续轨迹（无 CSP 连续位置模式接口）——本库是"点位运动"模型
- ❌ 运动中高频读位置——位置读取走 SDO（慢，几 ms 级），且 OP 状态下 pysoem 读 32 位对象会报错，库设计为"运动前 PREOP 读"
- ❌ 多线程并发调用——单连接无锁，SDO 非并发安全；**一个实例只允许一个线程调用**
- ❌ 事件 / 回调——无"到位/报警"回调，需应用层轮询 `get_status()` / `has_alarm()`
- ❌ 断电后自动恢复——重新上电后需应用层自行检查位置、设软限位、再使能

### 8.2 建议别这么写（反模式）

```python
# ✗ 别在运动过程中读位置(OP 下 SDO 读 32 位可能报错, 且慢)
rail.move_rel(50, block=False)
rail.get_position_mm()          # 不要这样

# ✗ 别长 sleep 不喂狗(>1s 触发 821B 看门狗报警, 驱动掉使能)
rail.move_rel(50, block=False)
time.sleep(2)                    # 期间无 tick(), 会触发 821B

# ✗ 别自己写 6040/6060 控制字(模式同步竞态 + PV 假成功, 库已封装)
# ✗ 别忘 set_soft_limits(默认限位 ±0.15mm, PP 会被驱动器拒绝)
# ✗ 别跨线程共享一个 L3ECRail 实例
# ✗ 别把 move_rel(timeout=) 当"取消"用——超时只停止等待, 电机继续跑, 要停请调 stop()
```

### 8.3 推荐的安全写法

```python
from l3ec_rail import L3ECRail, L3ECRailError

with L3ECRail() as rail:                       # with 自动管理连接/关闭
    if rail.has_alarm():                       # ① 启动先查报警
        print('报警', f'{rail.get_alarm():04X}'); raise SystemExit

    rail.set_soft_limits(-50, 2014)            # ② 每次运动前设软限位(防撞机)
    rail.enable(mode=1)                        # ③ 使能(内部自动同步操作模式)

    try:                                       # ④ 运动包 try/except
        rail.move_rel(500.0, speed=50.0, acc=124.0)   # 阻塞等到位
        rail.move_rel(-500.0, speed=50.0)
    except L3ECRailError as e:                 # ⑤ 统一捕获库异常
        print('运动失败:', e)
        rail.stop()                            #    停机, 再决定是否继续
        raise
    rail.disable()                             # ⑥ 收尾断使能
```

要点：一个运动周期 = 设限位 → 使能 → 运动 → 断使能；异常统一走 `L3ECRailError`；所有 `block=False` 的自循环里必须周期性 `tick()`。

### 8.4 常见报错速查

| 报错 | 原因 | 处理 |
|---|---|---|
| `网卡已关闭, 写 ... 无效` / `SOEM Network interface is not initialized` | close() 后仍在调用 | 不要 close 后再用；用 with 管理生命周期 |
| `move_rel(block=True) 需先 enable()` | 未使能就运动 | 先 `enable()`；或改用 `move_abs`/`jog`（内部自动使能） |
| `move_rel 需 PP 模式, 当前 6061=N` | 模式残留 | `enable(mode=1)` 会自动同步；不要自行写 6060h |
| `运动超时(xs)` | timeout 太短 / 目标没走到 | 检查距离与速度是否匹配；**超时后电机仍在跑**，要停请调 `stop()` |
| `PP 目标未被驱动器接收` | 目标被软限位拒绝 / 触发未生效 | 检查目标与当前位置是否在软限位内（库已提前 `_check_target` 拦截） |
| `目标 ... 超出软限位` | 目标越界 | 调整目标，或临时放宽软限位后回安全区 |
| `进 8 失败` / `进 11 失败` | EtherCAT 状态切换失败，通常伴随报警 | 看 603Fh；821B 类重新连接即可；8301 需断电 |
| `报警 8301 无法软复位, 需断电重启` | 撞挡块堵转(Er102) | **断电重启**，无法软件恢复 |
| `使能失败: 6041=.. 603F=8301` | 堵转报警未清 | 断电重启 |
| `距离 ... 超 int32 范围(±31986mm)` | mm/units 参数异常 | 检查是否单位写错 / 参数过大 |
| `模式同步失败` | 极少见竞态 | 重试 `enable()` |

> 通用原则：遇到任何 `L3ECRailError` → 先 `stop()` 停机 → 读 `get_alarm()` 判断 → 821B 类重新连接，8301 类断电，其余先 `fault_reset()` 再重试。

### 8.5 Linux / Ubuntu 移植说明（ROS 环境重点看）

**结论：好移植。** 核心依赖 pysoem（SOEM 的 Python 绑定）本就是 Linux 原生项目，Linux 下安装比 Windows 更省事（Windows 需装 Npcap，Linux 不需要）。

| 项 | Windows | Linux/Ubuntu |
|---|---|---|
| 依赖安装 | `pip install pysoem` + Npcap 运行时 | `sudo apt install gcc make pkg-config` + `pip install pysoem`（自动编译 SOEM） |
| 权限 | 需管理员 | 需 root：`sudo python ...`，或 `sudo setcap cap_net_raw+ep $(which python3)` 后免 root |
| 网卡 | 自动枚举（有线） | 自动枚举通常可用；选错时显式传 `L3ECRail(adapter='enp3s0')`（`ip link` 查名） |
| 中文日志 | gbk 控制台 | **第 35 行 `sys.stdout.reconfigure(encoding='gbk', ...)` 建议改为 `'utf-8'` 或删除**——Linux 终端是 utf-8，gbk 输出会乱码（不删也能跑，仅日志显示问题） |
| 测试脚本 | 直接 `python xxx.py` | 完全相同，无平台相关代码 |

其他注意：
- `l3ec_rail.py` 与全部测试脚本仅用标准库 + pysoem，无绝对路径/无 GUI/无 Windows API，复制即用。
- 1ms 喂狗由 PC 端 best-effort 执行，EtherCAT 同步周期由驱动器 DC 决定，普通 Ubuntu 上 `time.sleep(0.001)` 精度足够；若宿主机高负载，可把 `L3ECRail(cycletime=0.002)` 放宽。
- 控制层若用 ROS：建议独立进程运行本库（socket/action 对接），避免与本库的 SDO 轮询抢主循环。

---

## 9. 底层协议资料（供查阅 / 修改）

本目录随附 `底层协议资料/` 子目录，包含驱动与电机的手册全文与协议快照，控制层可自行查阅、修改或从中扩展新功能（如自定义对象读写）。文件均来自雷赛官方资料，**提取自 PDF 原文、保留分页标记**（每页以 `=== PAGE N ===` 分隔）。

### 9.1 资料清单

| 文件 | 大小 | 内容覆盖 |
|---|---|---|
| `L3EC_manual.txt` | 0.6 MB | **L3EC 伺服驱动器手册全文**：EtherCAT/CoE 对象字典（CiA402 全对象）、操作模式编码、报警码表、状态机、参数说明。**一切协议的权威来源** |
| `M_servo.txt` | 0.1 MB | M 系列伺服电机选型手册（配套电机 M3-0604 规格/接线） |
| `MnW_motor.txt` | 0.1 MB | Mn-W 无电池绝对值编码器电机选型手册（绝对值编码器机制） |
| `l3ec_config.json` | — | 驱动器出厂默认参数快照（软限位 ±10000 单位等，早期提取记录） |

### 9.2 协议获取途径（控制层的 AI 可据此快速上手）

- **来源**：深圳市雷赛智能控制股份有限公司（Leadshine）官网技术资料库，版本 **2026/5**。
- **服务热线**：400-6666-158（全国）/ 400-155-8078（机器人核心部件专属）。
- **重下方式**：官网搜"L3EC 系列伺服驱动器使用手册"、"M系列伺服电机选型手册"、"Mn-W 绝对值伺服电机选型手册"，PDF 转 txt 即可（本包内的即转换产物）。

### 9.3 关键协议事实速查（非标准点必须注意）

| 项 | 事实 | 手册位置 |
|---|---|---|
| 操作模式编码 | **非标准 CiA402**：`6060h` 中 1=PP、3=PV、4=PT、6=HM（标准中 6=HM 同，但无 CSP） | 手册对象字典章 6060h |
| 触发"空 PP"同步模式 | 写 `607Ah`=当前位置 + `6040h`=0x005F 可强制 `6061h` 同步为 `6060h` | 见经验集（驱动竞态） |
| 报警码 | `603Fh`：0x821B=Er81B 看门狗、0x8301=Er102 堵转、0x8304=Er104 低速过载 | 手册报警章节（txt 中搜 `Er102` / `Er104` / `821B`） |
| 电子齿轮 | `6092h`：8388608 指令单位/转；`608Fh`：131072 编码器计数/转 | 手册对象字典章 |
| 单位标定 | **67137 指令单位 = 1mm**（实测，非手册值） | 见本 README 第 2 章 |
| 编码器 | Mn-W 无电池绝对值编码器（断电保位 ±0.001mm 实测） | MnW_motor.txt |

### 9.4 给控制层 AI 的上手建议

直接让 AI 读取 `底层协议资料/L3EC_manual.txt` 即可，例如：
```
读 L3EC_manual.txt: 
1) 找出 6060h/6061h 的操作模式编码, 验证 1/3/4/6 分别是什么;
2) 列出所有 CiA402 标准对象 6040/6041/6064/607A/607D/608F/6092 的定义;
3) 搜索 Er102 / Er104 对应的报警码与复位方法。
```
txt 有分页标记，按关键词 `grep` 定位比 PDF 更快；对象字典内容与库内 `l3ec_rail.py` 的 SDO 读写一一对应，可交叉验证。

---

## 10. 测试与文档清单

| 文件 | 说明 |
|---|---|
| `l3ec_rail.py` | **运动控制库**（本交付核心，控制层只需 import 它） |
| `l3ec_stress_test.py` | 压力测试（70/70 通过）：非法参数/超限/重复 close/越界/断连续用/异常恢复/越原点撞挡块 |
| `smoke_test.py` | 冒烟测试（37/37 通过）：逐一检测库函数路径 |
| `l3ec_boundary_probe.py` | 机械边界探测（实测正向边界 ≈ 2019mm，软限位定 [-50,2014]） |
| `l3ec_sweep.py` | 全行程往返稳定性（`python l3ec_sweep.py N` 跑 N 趟） |
| `l3ec_rail_verify.py` | 50mm 位移精度验证 |
| `example.py` | 最小示例 |
| `底层协议资料/` | 驱动/电机手册全文（L3EC_manual.txt 等，见第 9 章） |
| `L3EC_经验集.md` | **调试/排查经验全集**（报警码、模式同步竞态、边界实测、安全规范） |
| `导轨硬件同步.md` | 硬件清单/电气接线/精度指标/进度 |

---

## 11. 版本记录

| 版本 | 日期 | 说明 |
|---|---|---|
| v1.3 | 2026-08-16 | 新增上位机 config 调参层：`apply_config()`/`set_jog_speed_rpm(rpm)`/`set_jog_acc_ms_per_1000rpm(ms)`/`set_jog_torque_pct(%)`/`set_recip_times`/`set_recip_wait_ms`/`set_inertia_ratio`/`set_rigidity`（对象 2603h/2604h/2621h/2622h/2625h/2003h/2004h，单位与雷赛调试软件完全一致）；`jog` 支持 rpm、新增 `reciprocate()` 往复运动、rpm/ms-per-1000rpm 换算族。实测 7 对象写读回一致、OP 下写 2xxx 参数对象报 General error（须 PREOP 写）、2xxx 对象为 u32 |
| v1.2 | 2026-08-16 | 压力测试 **70/70 通过**；修复 6060/6061 模式同步竞态（空 PP 触发同步）、PP ack 残留、零位移短路、越原点恢复；实测机械边界 +2019mm、软限位 [-50,2014]；确认 8301 堵转需断电、821B 看门狗需持续喂狗；新增 l3ec_stress_test.py / l3ec_boundary_probe.py / 经验集 / 第8章"给控制层的对接建议" / 第9章"底层协议资料"（附手册全文） |
| v1.1 | 2026-08-16 | smoke 测试 37/37 全过；修复 stop() 属性调用 bug、jog() 改用 PV 模式3(非标准)、move_abs 自动使能、新增 tick() 喂狗接口；新增 smoke_test.py |
| v1.0 | 2026-08-15 | 首次交付：封装完成，实测验证（50mm 定位、全行程往返、5.6转/s 稳定性、断电保位） |
