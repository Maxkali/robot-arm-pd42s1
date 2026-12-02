# AI 视觉引导 4-DOF 机械臂 · 抓料投炉自动化系统

基于 **PD42S1 闭环步进电机** + **eye-to-hand + eye-in-hand 双阶段视觉** 的桌面级工业机械臂系统。仿真/硬件双模式，无硬件也能直接跑 demo。

> 工作流程：全局固定摄像头粗定位物料 → 腕部近距摄像头精修抓取角度 → 机械臂直线下降抓取 → 提升 → 平移到料炉上方 → 投入 → 复位。

---

## 🧰 硬件配置

| 部件 | 说明 |
|------|------|
| 机械臂 | 4-DOF 桌面机械臂（底座+肩+肘+腕），可选第5轴腕部翻滚 |
| 电机驱动 | PD42S1 闭环步进电机 × 5（RS485 总线，地址 1–5） |
| 上位机 | Python 3.9+，pyserial / numpy / opencv-python |
| 视觉 | eye-to-hand 固定摄像头（全局定位）+ 可选 eye-in-hand 腕部摄像头（近距精修） |

### 电机地址（RS485 总线）

| 电机 | 地址 | 说明 |
|------|------|------|
| base | 1 | 底座旋转 (J1) |
| shoulder | 2 | 大臂 (J2) |
| elbow | 3 | 小臂 (J3) |
| wrist | 4 | 腕部俯仰 (J4) |
| wrist_roll | 5 | 腕部翻滚 (J5) — 控制夹爪朝向，与位置解耦 |

### 机械臂几何参数

```
L1 = 50 mm   底座到大臂关节高度
L2 = 150 mm  大臂长度 (肩→肘)
L3 = 150 mm  小臂长度 (肘→腕)
L4 = 50 mm   腕部到夹爪末端长度
```

---

## 🚀 快速开始

### 1. 安装依赖

```bash
pip install -r requirements.txt
```

依赖清单：`pyserial>=3.5` / `numpy>=1.21.0` / `opencv-python>=4.5.0`

### 2. 仿真模式（无硬件，开箱即跑）

```bash
python main.py              # 单次 demo
python main.py --cycles 10  # 连续循环
```

输出示例：

```
============================================================
  AI 视觉引导 4-DOF 机械臂 - 抓料投炉自动化系统
  基于 PD42S1 闭环步进电机驱动器
============================================================
  模式: 软件仿真
  串口: COM3 @ 115200
  电机数: 5 (base shoulder elbow wrist wrist_roll)
============================================================

[初始化] 生成 3 个虚拟物料...
  物料 @ 像素(275,258), 方向 -23°
  ...

[运动学测试] 正运动学:
  home 位姿 -> 末端 (0.0, 0.0, 250.0) mm

[运动学测试] 逆运动学:
  (0.0,0.0,250.0) -> {'base': 0.0, 'shoulder': 90.0, 'elbow': 90.0, 'wrist': 0.0}

============================================================
  开始抓料投炉循环演示
============================================================
循环结果: 成功
当前状态: idle
```

### 3. 真实硬件模式

```bash
python main.py --real
```

**首次使用必改 `config.py`：**

```python
SERIAL_PORT = 'COM3'    # 改成你的 USB-RS485 串口号
SIMULATE    = False
```

运行后进入交互式控制台，支持：

| 命令 | 作用 |
|------|------|
| `[回车]` | 执行一次抓料投炉循环 |
| `q` | 急停退出 |
| `status` | 读取所有电机状态 |
| `angles` | 读取当前关节角 |
| `move <name> <angle>` | 单关节调试（如 `move base 45`） |

### 4. 单元测试

```bash
python -m pytest tests/ -v
```

测试覆盖：运动学 FK/IK 解、RS485 协议、腕部翻滚模式。

---

## 📦 模块架构

```
robot-arm-pd42s1/
├── main.py               # 入口：仿真循环 / 真实硬件控制台
├── config.py             # 集中配置（串口、电机地址、臂长、限位、点位、视觉参数）
├── pd42s1_driver.py      # PD42S1 闭环步进驱动（RS485 协议、读写电机、堵转检测）
├── robot_arm.py          # 机械臂控制器：FK/IK、关节/笛卡尔运动、同步轨迹、急停保护
├── trajectory_planner.py # T 型速度曲线同步规划器
├── ai_vision.py          # 全局视觉（HSV 颜色分割 + PCA/minAreaRect 方向检测 + 像素→mm）
├── wrist_vision.py       # 腕部近距视觉精修
├── grasp_planner.py      # 抓取规划（全局粗定位 → 腕部精修两阶段）
├── workflow.py           # 抓料投炉状态机（Gripper + FurnaceFeedingWorkflow）
├── visualize_demo.py     # 2D 轨迹可视化演示
├── demo_algorithm.py     # 算法单独演示
├── logger.py             # 统一日志（console + 文件轮转）
├── tests/
│   ├── test_kinematics.py
│   ├── test_protocol.py
│   └── test_wrist_roll.py
└── requirements.txt
```

### 数据流

```
固定摄像头 ──→ ai_vision.py ──→ 粗定位 (x, y, angle)
                                        ↓
                              robot_arm.py.move_to_xyz()
                                        ↓
腕部摄像头 ──→ wrist_vision.py ──→ 精修角度 (roll)
                                        ↓
                              robot_arm.py.move_to_xyz_linear()
                                        ↓
                              gripper.close() ── 抓取
                                        ↓
                              workflow.run_cycle() ── 提升 → 平移 → 投入 → 复位
```

---

## ✨ 核心特性

### 1. 正/逆运动学完整实现（带可达性检查）

```python
from robot_arm import Kinematics
kin = Kinematics(L1=50, L2=150, L3=150, L4=50)

# 正运动学
xyz = kin.forward({'base': 0, 'shoulder': 90, 'elbow': 90, 'wrist': 0})
# → (0.0, 0.0, 250.0) mm

# 逆运动学（余弦定理，自动检查可达性 + 关节限位）
ik = kin.inverse(100, 50, 180, wrist_angle=0)
# → {'base': 26.6, 'shoulder': ..., 'elbow': ..., 'wrist': ...}
```

### 2. T 型速度曲线同步运动

多关节同步启动、同步到位，运动平滑无卡顿：

```python
arm.move_joints_synced(target_joints, max_speed_deg_s=360, accel_deg_s2=1000)
```

### 3. 笛卡尔直线运动（每步重解 IK）

保证末端走直线，适用于垂直抓取/提升：

```python
arm.move_to_xyz_linear(x=100, y=50, z=20, wrist_angle=0, steps=20)
```

### 4. 两阶段视觉抓取

| 阶段 | 摄像头 | 作用 | 精度 |
|------|--------|------|------|
| 粗定位 | eye-to-hand 全局 | 找到物体 (x, y, angle) | 中（像素→mm 近似标定） |
| 精修 | eye-in-hand 腕部 | 重新识别物体主方向 | 高（近距放大检测） |

全局视觉方向检测同时支持 **PCA**（不规则形状更鲁棒）和 **minAreaRect**（长条物体最稳定）两种方法，退化时自动切换。

### 5. 第5轴腕部翻滚（全向抓取）

```python
config.WRIST_ROLL_AXIS = True   # 有第5轴 wrist_roll 电机
arm.set_wrist_roll(angle_deg=45) # 独立驱动夹爪旋转，不影响位置
```

没有第5轴时自动降级为**用底座旋转补偿**，但会有定位精度损失（代码里有警告提示）。

### 6. 安全保护

- **急停**：所有电机立即停止，`_emergency` 标志在所有运动循环中被检查
- **堵转检测**：每电机独立读取堵转状态，最多重试 3 次
- **关节限位**：每次 move 前检查 `JOINT_LIMITS`，超范围直接拒绝执行

---

## 📐 抓取点位（抓料投炉场景）

在 `config.py` 中预设：

| 点位 | 作用 |
|------|------|
| `home` | 初始待机位 |
| `pick_ready` | 准备下降（物体上方安全高度） |
| `pick` | 垂直下降到底执行抓取 |
| `lift` | 抓后提升 |
| `furnace` | 平移到炉口上方 |
| `place` | 下降投入 |

所有点位均为**关节空间角度字典**（以度为单位），运行时通过逆运动学关联到笛卡尔空间。

---

## 📁 文件结构说明

| 文件 | 规模 | 职责 |
|------|------|------|
| `pd42s1_driver.py` | 20 KB | RS485 协议实现 + PD42S1 读写命令，含堵转读取 |
| `robot_arm.py` | 15 KB | Kinematics FK/IK 类 + RobotArm 控制类（同步轨迹、直线运动、安全） |
| `visualize_demo.py` | 14 KB | matplotlib 2D 可视化（关节轨迹、末端轨迹） |
| `ai_vision.py` | 9.5 KB | HSV 颜色分割 + PCA/minAreaRect 方向分析 |
| `workflow.py` | 9.4 KB | FurnaceFeedingWorkflow 状态机 + Gripper 类 |
| `wrist_vision.py` | 6.4 KB | 腕部近距视觉（高精度角度检测） |

---

## ⚠️ 已知限制

1. **像素→mm 标定**：目前使用线性映射（`config.VISION['workspace_x/y']` → 200×150 mm），真实场景建议做棋盘格标定
2. **逆运动学**：目前只实现了肘朝上解（t3>0），没有肘关节翻转解
3. **相机标定**：`.gitignore` 排除了 `camera_calib.npz` 和 `calib_*.jpg`，说明项目预留了标定接入点但默认关闭

---

## 📄 License

MIT
