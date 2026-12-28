---
name: cr3a-vision-sorting-skills
description: Atomic robotics skills for Dobot CR3A single-arm offline vision-guided sorting with Intel RealSense D405 and local Qwen3-VL-4B (asynchronous tray feeding, open-vocabulary tray scanning, closed-loop slot picking, color-agnostic tube-jam inspection, and safe alarm reset).
version: "1.0.0"
license: MIT
metadata:
  robot: Dobot CR3A (TCP-IP-Python-V4)
  camera: Intel RealSense D405 (Eye-in-Hand)
  vlm: Local Qwen3-VL-4B (http://127.0.0.1:8000)
  coordinate_frame: User 4 / Tool 4
---

# CR3A Single-Arm Vision Sorting Atomic Skills

本技能集遵循标准化原子技能（Agent Skills）规范，对底层控制引擎（`load_tray.py`、`pick_by_color.py`）与工位配置（`config/config.json`）进行薄封装，提供统一命令行接口（CLI）与结构化 JSON 输出，便于独立测试或由上层具身智能体编排调用。

---

## 1. 原子技能清单

| 技能名称 | 脚本路径 | 核心职责 | 支持运行模式 |
| :--- | :--- | :--- | :--- |
| **`feed_tray`** | `skills/feed_tray.py` | 从 `P5` 履带停料位执行异步并行预推装盘（1~6 颗配额拦截、超时自动停带保护） | `dry-run` / `hover-p5` / `real` |
| **`scan_tray`** | `skills/scan_tray.py` | 移至 `P9` 固定俯拍位由 D405 采图，叠加洋红色 1~6 槽 SoM 标注并调用本地 VLM 识别各槽颜色 | `dry-run` / `real` |
| **`pick_slot`** | `skills/pick_slot.py` | 按指定槽位或颜色抓取物料放回 `P8` 料筒，自动串联 `P10` 卡料检测与 `P9` 抓后视觉复检闭环 | `dry-run` / `hover-only` / `real` |
| **`check_tube_jam`** | `skills/check_tube_jam.py` | 在 `P10` 检测位（或离线样本图）执行 CIE-Lab 梯度 + 内腔掩膜 + 8 扇区几何校验与 VLM 闭合圆环卡料判定 | `dry-run` / `real` |
| **`reset_alarm`** | `skills/reset_alarm.py` | 静音蜂鸣器（`DO 5 = 0`）、关闭放气阀与红灯、停带复位供料输出，可选经高空防扫筒路径安全退回 `P6` | `dry-run` / `real` |

---

## 2. 统一 CLI 调用规范

所有原子技能脚本均默认运行在 `--mode dry-run`（不连接真机），统一支持 `--help`、`--mode`、`--config` 与 `--json` 参数：

```powershell
# 1) 异步装盘（离线空跑 / 真机装盘 6 颗）
python3.13 skills/feed_tray.py --count 6 --mode dry-run --json
python3.13 skills/feed_tray.py --count 6 --mode real --json

# 2) P9 托盘视觉扫描（离线空跑 / 真机拍照识别）
python3.13 skills/scan_tray.py --mode dry-run --json
python3.13 skills/scan_tray.py --mode real --json

# 3) 指定槽位或颜色闭环抓放（离线空跑 / 悬停对准 / 真机抓放）
python3.13 skills/pick_slot.py --slots "1,3" --mode dry-run --json
python3.13 skills/pick_slot.py --color "蓝色" --mode hover-only
python3.13 skills/pick_slot.py --slots "5,2" --mode real --json

# 4) P10 料筒口无色偏卡料检测（离线样本验证 / 真机到 P10 实测）
python3.13 skills/check_tube_jam.py --image images/normal/d405_20261218_104627.jpg --mode dry-run --json
python3.13 skills/check_tube_jam.py --mode real --json

# 5) 告警静音与安全复位回 P6
python3.13 skills/reset_alarm.py --return-p6 --mode dry-run --json
python3.13 skills/reset_alarm.py --return-p6 --mode real --json
```

---

## 3. 输入输出 JSON 契约

传入 `--json` 时，所有运行过程日志重定向至 `stderr`，`stdout` 仅输出单条规范 JSON 对象：

```json
{
  "skill": "scan_tray",
  "mode": "dry-run",
  "ok": true,
  "exit_code": 0,
  "data": {
    "slots": {
      "1": "蓝",
      "2": "红",
      "3": "白",
      "4": "绿",
      "5": "蓝",
      "6": "白"
    },
    "available_colors": ["蓝", "红", "白", "绿"],
    "summary": "当前托盘剩余物料共 6 颗：蓝×2(槽1,5)、红×1(槽2)、白×2(槽3,6)、绿×1(槽4)"
  },
  "error": null
}
```

### 统一退出码定义

| 退出码 | 含义 |
| :---: | :--- |
| `0` | 技能正常执行完成（含 `dry-run` 校验通过） |
| `1` | 参数错误、软限位拦截、VLM 服务不可达或一般运行异常 |
| `2` | Phase 2 抓后视觉复检触发熔断停机（机械臂已退回 `P6` 并亮红灯） |
| `3` | `P10` 检出料筒口堵塞停机告警（机械臂原地停驻在 `P10`，红灯常亮） |
| `130` | 收到人工 `KeyboardInterrupt` 中断 |

---

## 4. 强制安全红线

1. **先离线与悬停，再驱动真机**：所有技能默认 `dry-run`；修改点位、更换吸盘或新编排任务前，必须先通过 `--mode dry-run` 全路径软限位校验及 `hover-p5` / `hover-only` 悬停核对。
2. **真机执行人工确认闸门**：任何 `--mode real`、`hover-p5`、`hover-only` 调用均须在可见前台终端经人工输入 `y` 确认现场净空、急停按钮在手、示教器全局速度比例 `>= 50%` 后执行。
3. **禁止运行期间进入工作区**：机械臂使能运行期间严禁伸手或伸入工具；任何卡料工况预设或故障排查仅允许在机械臂完全停机或安全暂停、确认下使能/无运动指令后进行。
4. **防抛料真空保持**：运行途中若触发异常或人工中断且吸盘正吸附物料，控制层保持真空吸气（`DO 10 = 1`）不释放，须人工安全承托后再通过示教器接管关断真空。
5. **全路径软限位保护**：所有笛卡尔坐标下发前强制校验 `User 4` 边界（`X ∈ [-300.0, 310.0]`、`Y ∈ [-160.0, 80.0]`、`Z ∈ [-30.0, 235.0]` mm），越界立即中止。
