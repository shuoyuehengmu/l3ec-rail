# L3EC 伺服导轨 EtherCAT 控制库

基于 **EtherCAT / CoE / CiA402**（pysoem）的雷赛 **L3EC-400** 伺服 + 滚珠丝杆直线模组（行程约 2 m）Python 运动控制库。已完成全流程实测标定与 smoke 测试，并提供面向控制工程师的交付文档。

## 硬件与环境

| 项目 | 说明 |
|---|---|
| 驱动器 | 雷赛 L3EC-400（EtherCAT 单从站，CoE / CiA402） |
| 执行机构 | 滚珠丝杆直线模组，全行程约 2000 mm |
| 通信 | Windows PC 有线网卡直连，`pysoem 1.1.13`（raw socket，不依赖网卡厂商驱动） |
| Python | 3.x |

## 主要特性

- **只读连接**：PREOP 下稳定读取 32 位位置对象（6064h 指令位置 / 6063h 编码器），不使能、不动作
- **PP 位置运动**：相对定位 `move_rel` / 绝对定位 `move_abs`，采用标准 PP 确认时序，支持同一使能期内连续多段运动
- **PV 点动**：`jog`（该从站 6060h 非标准 CiA402：1=PP / 3=PV / 4=PT / 6=HM）
- **回零 / 回原点**：`home`（HM 方法 35，当前位置记 0）、`go_to_origin`
- **安全机制**：软限位 607Dh、加速度/减速度、急停、故障复位、看门狗（1000 ms，1 ms PDO 喂狗）
- **防 Er81B**：看门狗加长 + 自动故障复位 + 断使能等待 + 回 INIT 三重防护
- **实测标定**：67137 指令单位/mm（三次实测最小二乘拟合，误差 ±0.1 mm 级）

## 快速开始

```python
from l3ec_rail import L3ECRail

with L3ECRail() as rail:                       # 连接 + PREOP（只读可用）
    print('当前位置:', rail.get_position_mm(), 'mm')
    rail.set_soft_limits(-50, 2005)            # 设软限位（安全，必设）
    rail.enable()                              # 使能（PP 模式）
    rail.move_rel(500.0, speed=50.0, acc=124.0)   # 正向 500 mm，50 mm/s
    rail.go_to_origin(speed=50.0)              # 回原点，自动断使能
```

## 核心接口

| 分类 | 函数 |
|---|---|
| 读取 | `get_position_units/mm/rev`、`get_encoder_position`、`get_statusword`、`get_status`、`get_alarm`、`has_alarm` |
| 参数 | `set_velocity`、`set_accel/decel`、`set_estop_decel`、`set_soft_limits`、`set_watchdog` |
| 运动 | `move_rel`、`move_abs`、`jog`、`stop`、`wait_arrived` |
| 状态机 | `enable`、`disable`、`estop`、`fault_reset`、`home`、`go_to_origin` |
| 工具 | `mm_to_units`、`units_to_mm`、`units_to_rev`、`rev_to_units`、`tick`（手动喂狗） |

完整说明见 [交付_控制接口/README.md](交付_控制接口/README.md)。

## 实测数据

| 项目 | 结果 |
|---|---|
| 标定 | 67137 单位/mm（导程 ≈ 124 mm/转，实测反推） |
| 50 mm 定位 | 实测位移 50.03 mm |
| 全行程往返 | 2000 mm，末端重复精度 ±0.2 mm，回原点残差 ≤0.15 mm |
| 速度档位 | 0.05 ~ 5.6 转/s（约 6 ~ 700 mm/s），5.6 转/s 全行程往返 10 趟稳定 |
| 断电保位 | 断电重启位置误差 ±0.001 mm |
| smoke 测试 | 37/37 通过（`python smoke_test.py`） |

## 目录结构

```
l3ec_rail.py          # 核心控制库
smoke_test.py         # 全函数 smoke 测试（37 项）
l3ec_sweep.py         # 全行程往返脚本（python l3ec_sweep.py [趟数]）
l3ec_rail_verify.py   # 50mm 位移验证
l3ec_stress_test.py   # 压力测试
L3EC_提取资料/         # 早期诊断脚本与手册文本
L3EC_xml/             # 从站 XML 设备描述
交付_控制接口/         # 面向控制工程师的交付包（库 + README + 示例）
   ├── README.md      # 控制细则（坐标/标定/对象/接口/安全）
   ├── example.py     # 快速上手示例
   ├── l3ec_sweep.py  # 全行程往返示例
   └── smoke_test.py  # smoke 测试
导轨硬件同步.md        # 硬件参数与标定记录
L3EC_经验集.md         # 调试经验汇总
```

## 安全提示

- 末端为机械极限（约 2000 mm），每次运动前请显式 `set_soft_limits()`。
- 首次使用先只读连接确认位置，再使能运动。
- 7 转/s 以上速度未验证，请自行评估机械冲击。
