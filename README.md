# CR3A Single-Arm Vision Closed-Loop Sorting System

基于 **Dobot CR3A 协作机械臂 + Intel RealSense D405 眼在手内相机 + 本地离线 Qwen3-VL-4B 多模态模型** 的产线供料、视觉分拣与异常自恢复闭环控制系统。

![CR3A 工位分区](images/workstation_layout.jpg)

| 分区 | 区域与职责 |
| :---: | :--- |
| **A** | 左侧透明存料桶与 `P8` 放料 / `P10` 卡料检测区 |
| **B** | 推料气缸、传输履带与 `P5` 扫描停料供料区 |
| **C** | CR3A 机械臂本体及末端 D405 相机 + 标配小吸盘执行单元 |
| **D** | 黑色料盘工作区（V1 为 6 槽结构化托盘 / V2 升级为大黑散料盘） |
| **E** | 三色警示灯、蜂鸣器与急停控制盒安全交互区 |

## Project Status & Roadmap

本项目按两阶段演进：

- **V1（已实现 · 结构化 6 槽托盘视觉闭环基座）**
  - 完成 CR3A TCP/IP 运动控制、全路径软限位保护、气路互锁破真空放料与防抛料保护。
  - 实现产线扫描位离位触发异步并行预推装盘（最多 6 颗配额拦截与超时停带兜底）。
  - 在固定拍照位（`P9`）使用 D405 **2D RGB 图像流** + 洋红色 Set-of-Mark（SoM）槽位标注 + 本地离线 `Qwen3-VL-4B` 完成开放式多色识别，支持单色、多色排序与槽号混合指令，配合托盘四角插值查表获取抓取坐标。
  - 实现放料后料筒口颜色无关几何卡料视觉检测（`P10`）与声光告警/5 秒周期自动复拍自恢复，以及抓后回 `P9` 视觉复检、漏吸单次安全重试与熔断停机闭环。
- **V2（规划中 · 非结构化真 3D 零坐标自主抓叠）**
  - 复用 V1 底层控制、安全守卫与本地多模态推理底座，面向大黑料盘无固定槽位、任意散乱摆放场景。
  - 引入标准眼在手（Eye-in-Hand）手眼标定与「高空粗定位 + 近距精测深」两步法，启用 D405 真实深度信息自主感知散放物料 3D 位姿、单件料厚与叠放塔顶高度，实现零预设点位的同色识别抓取与履带闭环叠放。
- **模块化演进（已封装原子技能 · Agent Skills）**
  - 已参照标准化原子技能（Agent Skills）规范，在根目录提供 [SKILL.md](SKILL.md) 并在 `skills/` 目录下完成 5 个薄封装原子技能脚本（`feed_tray.py`、`scan_tray.py`、`pick_slot.py`、`check_tube_jam.py`、`reset_alarm.py`），统一支持 `--mode dry-run|real` 与 `--json` 结构化输出。

---

## Safety Notice

控制真实物理机械臂涉及碰撞与夹伤风险，运行前请严格遵守以下安全规范：

1. **先仿真与悬停，再运行真机**：修改配置、更换吸盘或微调点位后，必须先执行 `--mode dry-run` 验证全路径软限位，再执行 `--mode hover-p5` / `--mode hover-only` 在 `+50mm` 安全高度目视确认对准，无误后方可切换 `--mode real`。
2. **急停就绪与运行区净空**：真机运行前确认物理急停按钮触手可及、机械臂与外设工作区无障碍物，示教器全局速度比例 `>= 50%`。
3. **禁止运行期间进入工作区**：机械臂使能并处于运行状态时，严禁将手或工具伸入运动范围；任何卡料工况预设或故障排查，均仅允许在机械臂完全停机或安全暂停、确认下使能/无运动指令后进行。
4. **异常中断防抛料**：运行中若发生异常或人工中断且吸盘正吸附物料，程序会保持真空开启不释放，须先安全承托物料再通过示教器人工接管关闭真空。

---

## System Architecture

```mermaid
flowchart TD
    subgraph P["Perception Layer"]
        CAM["RealSense D405 (640x480 RGB, Eye-in-Hand)"]
        SOM["P9 Tray Crop + Magenta SoM 1-6 Overlay"]
        ROI["P10 Tube Cavity CIE-Lab Gradient Contour"]
        DI["Line Sensors (DI 6 Hopper / DI 7 Scan / DI 9-10 Limits)"]
    end

    subgraph D["Decision Layer"]
        VLM["Local Offline Qwen3-VL-4B (127.0.0.1:8000)"]
        NLP["Open-Vocabulary Color & Slot Command Parser"]
        JAM["Pixel/Sector Check + VLM Closed-Ring Verification"]
        VERIFY["Post-Pick P9 Verification & Single-Retry State Machine"]
    end

    subgraph M["Motion & Line Control Layer"]
        FEED["DI 7 Cleared Async Pre-Feeding & Batch Quota"]
        SDK["Dobot CR3A TCP Dashboard (User 4 / Tool 4)"]
        TRAJ["High-Clearance Anti-Sweep Trajectory"]
        AIR["Interlocked Vacuum / Blow Release Timing"]
    end

    subgraph S["Safety Guard Layer"]
        LIM["User 4 Full-Path Soft Limits"]
        HOLD["Part-Retention Vacuum Hold on Fault"]
        ALARM["Red Light + 2s Buzzer + 5s Auto-Recheck Recovery"]
        GATE["Human Confirm Gate + Exit Safe Shutdown"]
    end

    CAM --> SOM --> VLM --> NLP
    CAM --> ROI --> JAM --> VLM
    DI --> FEED
    NLP --> VERIFY --> SDK
    FEED --> SDK
    SDK --> TRAJ --> AIR
    LIM -.->|"Pre-Command Check"| SDK
    HOLD -.->|"Fault Guard"| AIR
    JAM --> ALARM
    GATE -.->|"Startup Gate"| SDK
```

### Hardware & IO Overview

- **核心硬件**：Dobot CR3A 机械臂（TCP 端口 `29999` / `30004`）、Intel RealSense D405（USB 3.0）、标配小口径真空吸盘、产线推杆与履带、真空/破真空双电磁阀、光电/限位传感器、三色警示灯与蜂鸣器。
- **控制柜 IO 概览**：
  - **DO**：`DO 2` 推杆运行、`DO 3` 推杆方向（0=前/1=后）、`DO 4` 履带电机、`DO 5` 蜂鸣器、`DO 6/7/8` 绿/黄/红三色灯、`DO 9` 破真空放气阀、`DO 10` 真空吸气阀。
  - **DI**：`DI 6` 料仓有料、`DI 7` 扫描停料位有料、`DI 9` 推杆前限位、`DI 10` 推杆后限位。

---

## Quick Start

### 1. 环境与依赖安装

已验证运行环境：**Windows 11 + PowerShell + Python 3.13.14**。

```powershell
# 1) 安装 Python 第三方依赖
python3.13 -m pip install -r requirements.txt

# 2) 获取越疆官方 TCP-IP-Python-V4 SDK（如仓库中尚未包含 sdk/ 目录）
git clone https://github.com/Dobot-Arm/TCP-IP-Python-V4.git sdk

# 3) 基于示例模板创建本机配置文件，并按工位实测更新 IP 与点位坐标
Copy-Item config/config.example.json config/config.json
```

### 2. 启动本地离线视觉推理服务

控制脚本通过 HTTP 回环地址调用本地常驻 `Qwen3-VL-4B` 服务（代码内已显式绕过本机 HTTP 代理直连回环）：

- 健康检查：`GET http://127.0.0.1:8000/health`（应返回 `{"status": "ok", ...}`）
- 推理接口：`POST http://127.0.0.1:8000/infer`（请求体 `{"image": "<图片绝对路径>", "prompt": "<提示词>", "max_tokens": 512}`，返回 `{"answer": "...", "elapsed_sec": ...}`）

### 3. 核心运行命令（PowerShell）

所有真机模式命令均需在可见前台 PowerShell 窗口中执行，并在启动前经人工确认。

```powershell
# 1) 离线路径与软限位空跑校验（不连接真机）
python3.13 load_tray.py --count 6 --interactive-sort --mode dry-run

# 2) 全流程交互运行（异步装盘 6 颗 + P9 拍照多轮交互分拣）
python3.13 load_tray.py --count 6 --interactive-sort --mode real

# 3) 托盘已有料：直接多轮交互分拣
python3.13 pick_by_color.py --interactive --mode real

# 4) 全流程非交互按序一键清空
python3.13 load_tray.py --count 6 --sort-colors "蓝,白,红,其余" --mode real

# 5) 悬停对准验证（+50mm 悬停，不下探、不开真空、不动履带）
python3.13 load_tray.py --mode hover-p5
python3.13 pick_by_color.py --color 蓝 --mode hover-only

# 6) 告警静音与高空安全复位回 P6
python3.13 pick_by_color.py --reset-alarm --return-p6 --mode real
```

### 4. 交互模式自然语言输入示例

进入交互选色提示后，支持颜色、槽位编号或混合顺序指令：

- 单色指令：`蓝色`、`把白色的拿回存料桶`
- 多色顺序：`先回收蓝色，再回收红色`、`蓝,白,绿`
- 槽位与混合指令：`依次回收 5 号槽和 2 号槽`、`先把 1 号和 3 号槽收走，再回收白色`
- 清盘与退出：`全部清空` / `其余`；输入 `q` 或 `退出` 安全返回 `P6`

---

## Documentation & Skills

- [SKILL.md](SKILL.md)：标准化原子技能调用规范与输入/输出 JSON 契约（对应 `skills/` 下 5 个薄封装脚本：`feed_tray.py`、`scan_tray.py`、`pick_slot.py`、`check_tube_jam.py`、`reset_alarm.py`）
- [docs/PROJECT_SUMMARY.md](docs/PROJECT_SUMMARY.md)：项目进展、核心技术原理、全流程操作维护规范及常见问题总结（可直接导入内部技术知识库）
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)：研发详尽手册（代码模块结构、配置参数说明、工位点位与关节角参考、离线回归验收方法）
