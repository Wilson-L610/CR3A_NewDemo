# 本地研发与架构详尽手册（ARCHITECTURE）

本文档面向参与本仓库二次开发与工位维护的工程师，完整记录已实测软件环境、代码模块与核心函数结构、`config/config.json` 全量字段说明、当前工位小吸盘 `User 4 / Tool 4` 精确点位表以及离线回归验收方法。

---

## 1. 已验证运行环境与依赖

- **操作系统**：Windows 11 x64（PowerShell 5.1）
- **Python 解释器**：`Python 3.13.14`（命令行入口 `python3.13`）
- **实测第三方依赖版本（详见 `requirements.txt`）**：
  - `pyrealsense2 == 2.59.2.11152`（运行时 `rs.__version__ == 2.59.2`）
  - `opencv-python == 5.1.0.95`（运行时 `cv2.__version__ == 5.1.0`）
  - `numpy == 2.5.4`
  - `requests == 2.34.2`（由 `sdk/dobot_api.py` 依赖）
- **越疆 SDK**：`Dobot-Arm/TCP-IP-Python-V4`（V4.6.6），位于 `sdk/` 目录，主控模块引入 `DobotApiDashboard`。
- **本地视觉推理服务**：监听 `http://127.0.0.1:8000`（`/health` 与 `/infer`），全仓库 HTTP 请求使用 `urllib.request.build_opener(urllib.request.ProxyHandler({}))` 绕过系统代理直连回环。

---

## 2. 代码模块与核心函数结构

### 2.1 `pick_by_color.py`（核心控制、视觉与闭环引擎）
- **安全配置与软限位守卫**：
  - `load_config(config_path)`：加载并校验 `config/config.json`，强制检查代码级硬上限（`HARD_MAX_SPEED_FACTOR = 100`、`HARD_MAX_BLOW_PULSE_SEC = 3.0`、`HARD_MAX_RETRIES_PER_SLOT = 1`、`HARD_MAX_LOAD_COUNT = 6`）。
  - `check_soft_limits(pose, soft_limits, label)`：在所有 `MovJ` / `MovL` 下发前校验 6 维有限数值及 `User 4` XYZ 边界，越界抛出 `SafetyError`。
- **开放式多色与槽号混合指令解析**：
  - `parse_target_color(text)` / `normalize_slot_color(raw)`：内置 14 种中英文颜色别名，同时通过正则兜底提取任意中文“XX色”新颜色词，不设固定颜色白名单。
  - `parse_color_sequence(text, available_colors)`：解析多色有序指令及 `全部/其余` 关键字。
  - `parse_pick_plan(text, current_slots)` / `group_pick_plan_by_color(plan)`：支持单色、多色顺序、阿拉伯/中文槽号（`1~6` / `一~六`）、槽号与颜色混合指令及同色重复提及穿插拆分。
- **D405 采图与双场景视觉管线**：
  - `capture_d405_headless(camera_cfg, save_dir, tag)`：丢弃前 `warmup_frames`（15 帧）预热帧后无头保存单帧 `640×480` 彩图；在 `finally` 中强制 `pipeline.stop()` 与 `gc.collect()`，遇瞬态 USB/UVC 占用自动重试最多 4 次。
  - `build_som_image()` / `recognize_tray_slots()`：按 `som.crop_box` 裁除右侧 6 方槽并绘制洋红色 `[255, 0, 255]` 方框与 `1~6` 编号，输出 `images/debug_som.jpg`，调用本地 VLM 并经 `parse_vlm_slots()` 解析严格 JSON。
  - `build_p10_check_image()` / `_inspect_p10_edge_stats()` / `detect_p8_tube_jam()`：按 `p8_check.roi_box` 裁剪 `P10` 图像，在 CIE-Lab 三通道上经高斯模糊 + Sobel 取最大梯度，以 `inner_mask_radius = 66` 掩膜提取料筒内腔轮廓并保存 `images/debug_p10_check.jpg`；先执行有效白像素（`>= 600px`）与 8 扇区覆盖（`>= 4`）硬校验，再由本地 VLM 输出 `has_closed_white_ring` 判定卡料。
- **机械臂控制类 `DobotV4Controller`**：
  - `connect_and_init()`：建立 29999 端口连接，必要时自动 `RequestControl()`、`ClearError()`、按 `RobotMode()` 判断跳过或执行 `EnableRobot()`，下发 `User(4)`、`Tool(4)`、`SpeedFactor(50)`、`CP(0)` 并清零 `DO 9`、`DO 5` 与三色灯。
  - `sync()` / `wait_stationary()`：先读 `GetCurrentCommandID()` 再读 `RobotMode()`（消除竞态窗口），监测报警/碰撞状态（`mode in (9, 11)`），结合位置误差与相邻采样零位移连帧计数实现 V4 同步；`P8` 放料前后调用 `wait_stationary()` 强制静止屏障。
  - `switch_to_suction()` / `switch_to_release()`：实现 `DO 9` 与 `DO 10` 气路互锁切换（`DO 10=0 → valve_switch_gap_sec → DO 9=1 → finally DO 9=0`）。
  - `safe_move_to_p6()` / `safe_move_to_p9()`：当前位姿 `X < 0`（料筒/P10 侧）时自动先抬升至 `P8.Z + 30mm` 再经 `P6_high` 高空水平退回。
  - `trigger_jam_alarm()` / `silence_and_reset_alarm()`：控制红灯 `DO 8 = 1` 常亮与蜂鸣器 `DO 5` 定时短响 `2.0s` 静音复位。
- **业务编排与闭环**：
  - `execute_pick_and_drop()`：完整单槽取料 → 经 `P6_high` / `P8_safe` 低速静止放料 → 经 `P8_safe` 赴 `P10` 卡料检测与每 `5.0s` 自动复拍自恢复 → 经 `P8_safe` / `P6_high` 回 `P6`。
  - `run_post_verify_closed_loop()`：抓后回 `P9` 视觉复检；漏吸仅对漏吸槽位延长吸稳至 `0.75s` 重试 1 次；异常残留或连续未清空触发熔断回 `P6`（退出码 `2`）。
  - `run_interactive_sort_loop()` / `run_color_sort_cycle()`：多轮交互选色与单色/批量分拣循环；支持 `--reset-alarm [--return-p6]` 独立告警复位。

### 2.2 `load_tray.py`（异步并行供料装盘与全流程入口）
- `feed_one_piece()`：单件闭环供料——前置 `DI 10` 推杆回位检查 → 料仓空履带清扫（`6.0s`）或推杆前推/退杆至 `DI 7 = 1` → 立即停履带 + 连续 3 次消抖；异常或取消时 `finally` 调用 `stop_feeder_outputs()` 复位 `DO 2/3/4`（不触碰 `DO 10`）。
- `pick_from_p5_and_place()`：`P6 → P5+50mm → P5+10mm`（预吸 `1.5s`）`→ P5`（吸稳 `0.4s`）`→ P5+100mm`；检测到 `DI 7 == 0` 立刻通过回调 `launch_prefeed_on_di7_low()` 启动后台预推线程，机械臂同步经 `P6` 将物料装入托盘槽位（`strict_sync` + `0.25s` 消抖 + `1.0s` 放气 + `0.2s` 落稳）。
- `claim_push_quota()`：由 `threading.Lock` 保护，严格确保累计推料次数不超过 `--count` 与硬上限 `6`。
- `execute_hover_p5()` / `run_sort_sequence()`：分别提供 `P5 +50mm` 无接触悬停对准及装盘后固定顺序分拣串联。

### 2.3 独立测试与回归脚本
- `test_p10_jam_vlm.py`：批量遍历 `P10` 正常/卡料对照图目录（优先 `p8_check.ref_*_dir`，自动回退至 `images/normal` 与 `images/jammed`），验证当前 9 张样本（2 张正常 + 7 张卡料）是否达到 100% 准确（零漏报、零误报）。
- `test_tray_vlm.py`：自动选取 `images/` 下最新一张原始托盘图生成 `images/debug_som.jpg` 并调用本地 VLM 输出 1~6 槽识别 JSON。
- `test_d405.py`：启动 RealSense D405 彩图与深度流对齐预览，中心显示测距（mm），按 `s` 保存彩图，按 `q` 退出。

---

## 3. `config/config.json` 配置参数全量说明

| 配置块 | 关键参数与当前生效值 | 工程含义 |
| :--- | :--- | :--- |
| **`robot`** | `ip="192.168.201.1"`, `dashboard_port=29999`, `feedback_port=30004`, `user=4`, `tool=4`, `speed_factor=50`, `max_speed_factor=80`, `place_speed_factor=20`, `motion_timeout_sec=60.0` | 通信参数、生效坐标系、全局速度/上限、`P8` 末段速度及运动到位超时 |
| **`safety`** | `soft_limits`: `x=[-300.0, 310.0]`, `y=[-160.0, 80.0]`, `z=[-30.0, 235.0]`；`tray_hover_offset_z=50.0`, `p8_hover_offset_z=30.0`, `photo_settle_sec=0.5`, `suction_hold_sec=0.4`, `drop_settle_sec=0.3`, `post_drop_dwell_sec=0.4`, `p8_sync_pos_tol_mm=0.5`, `p8_sync_still_tol_mm=0.15`, `p8_sync_stable_hits=3`, `valve_switch_gap_sec=0.05`, `blow_pulse_sec=1.5`, `max_blow_pulse_sec=3.0` | 软限位、净空高度、同步容差、放料消抖/落稳与破真空放气参数（注：代码 `.get()` 对 `post_drop_dwell_sec` 回退值为 `0.60`，实际运行以配置 `0.4` 为准） |
| **`io`** | `vacuum_do=10`, `blow_do=9`, `buzzer_do=5`, `light_green_do=6`, `light_yellow_do=7`, `light_red_do=8`, `enable_stack_light=true`, `pusher_run_do=2`, `pusher_dir_do=3`, `belt_do=4`, `hopper_has_part_di=6`, `scan_has_part_di=7`, `pusher_front_limit_di=9`, `pusher_back_limit_di=10` | 控制柜数字量输出/输入端口映射（与 `lua_backup/src0.lua.txt`、`src1.lua.txt` 保持一致） |
| **`camera`** | `width=640`, `height=480`, `fps=30`, `warmup_frames=15` | D405 RGB 采集分辨率、帧率与预热丢帧数 |
| **`vlm`** | `health_url="http://127.0.0.1:8000/health"`, `infer_url="http://127.0.0.1:8000/infer"`, `timeout_sec=120`, `max_tokens=512` | 本地 Qwen3-VL-4B 接口地址、超时与最大输出 token |
| **`som`** | `crop_box=[115, 85, 322, 390]`, `slot_radius=42`, `color_bgr=[255, 0, 255]`, `slots` 1~6 中心像素 | `P9` 画面裁剪框与洋红色 6 圆槽 SoM 标注参数 |
| **`closed_loop`** | `enable_post_verify=true`, `max_retries_per_slot=1`, `retry_suction_hold_sec=0.75` | Phase 2 抓后回 `P9` 复检开关、单槽重试上限与重试吸稳时长 |
| **`p8_check`** | `enabled=true`, `pose_name="P10"`, `settle_sec=0.5`, `jam_buzzer_sec=2.0`, `jam_recheck_interval_sec=5.0`, `jam_max_recheck_rounds=0`, `roi_box=[195, 125, 435, 365]`, `tube_center=[315, 241]`, `tube_mask_radius=96`, `inner_mask_radius=66`, `edge_grad_threshold=15.0`, `min_ring_white_px=600`, `min_ring_sectors=4`, `max_tokens=128` | `P10` 卡料视觉检测 ROI、几何硬校验阈值、报警与自恢复周期（`jam_max_recheck_rounds=0` 表示持续等待自恢复） |
| **`feeder`** | `max_batch_count=6`, `p5_hover_offset_z=50.0`, `p5_pre_suck_offset_z=10.0`, `p5_pre_suck_sec=1.5`, `p5_liftoff_offset_z=100.0`, `tray_place_settle_sec=0.25`, `tray_place_blow_sec=1.0`, `tray_post_release_sec=0.2`, `poll_interval_sec=0.05`, `pusher_limit_timeout_sec=6.0`, `belt_travel_timeout_sec=6.0`, `belt_sweep_timeout_sec=6.0`, `scan_debounce_count=3`, `max_push_attempts_per_piece=8`, `enable_parallel_prefeed=true`, `parallel_prefeed_delay_sec=0.0` | `P5` 取料、托盘放料气路时序、供料器超时与并行预推配置 |

---

## 4. 当前工位实测点位表（小吸盘 `User 4 / Tool 4`）

> 以下数值直接核对自当前工位 `config/config.json`；单位：位置 `mm`，姿态与关节角 `°`。

### 4.1 固定点位 `P1–P10` 与参考关节角 `joints_ref`

| 点位 | 用途说明 | 笛卡尔位姿 `[X, Y, Z, Rx, Ry, Rz]` | 参考关节角 `[J1, J2, J3, J4, J5, J6]` |
| :---: | :--- | :--- | :--- |
| **`P1`** | 托盘点2（槽 2 右上） | `[236.9248, -40.7250, -23.7997, -179.8418, -0.0730, 90.1241]` | `[116.7466, 21.7850, 100.0637, -32.7945, -90.1633, 40.9909]` |
| **`P2`** | 托盘点3（槽 1 左上） | `[276.9238, -41.4428, -23.7998, -179.5418, -0.0735, 90.1237]` | `[121.4418, 27.4407, 90.9287, -29.1835, -90.5416, 45.6997]` |
| **`P3`** | 托盘点1（槽 5 左下） | `[277.8871, 38.6520, -23.8000, -179.5418, -0.0736, 90.1237]` | `[127.8794, 18.4082, 105.0808, -34.3034, -90.5524, 52.1180]` |
| **`P4`** | 托盘点4（槽 6 右下） | `[237.8245, 38.9516, -23.8001, -179.5418, -0.0736, 90.1238]` | `[122.9987, 12.1135, 113.9390, -36.8675, -90.4346, 47.2288]` |
| **`P5`** | 流水线扫描停料取料位 | `[-43.8437, -120.1621, 13.0444, -179.5418, -0.0736, 90.1238]` | `[73.4540, 9.0393, 107.6258, -27.1879, -89.8798, -2.2319]` |
| **`P6`** | 安全过渡与收尾位（home） | `[142.0447, -86.4122, 107.3615, 180.0000, 0.0001, 90.0000]` | — |
| **`P7`** | 覆盖原点参考位 | `[68.5914, -80.2019, 117.3833, -179.9839, 0.8606, -59.5783]` | — |
| **`P8`** | 存料桶口居中放料位 | `[-228.2092, -123.4164, 195.4074, -179.9840, 0.8607, -59.5786]` | `[48.2516, 14.5850, 54.2182, 21.5140, -90.2001, 122.6982]` |
| **`P9`** | 托盘固定拍照位（`P_photo`） | `[157.2742, -17.5119, 95.2208, -179.6174, 1.4845, -62.8824]` | — |
| **`P10`** | 料筒口卡料检测位（`P_check`） | `[-289.4715, -138.6469, 212.7074, -179.9840, 0.8607, -59.5785]` | `[43.6113, 29.1537, 27.7614, 33.4293, -90.2616, 118.1245]` |

### 4.2 1~6 号托盘圆槽抓取坐标与 SoM 像素中心

托盘取放高度由 `get_slot_pose()` 强制以 `tray.pick_z = -23.8000` 生效：

| 槽号 | 画面位置 | 角点映射 | 物理抓取位姿 `[X, Y, Z, Rx, Ry, Rz]` | SoM 中心 `(cx, cy)` px |
| :---: | :---: | :--- | :--- | :---: |
| **1** | 左上 | `P2`（托盘点3） | `[276.9238, -41.4428, -23.8000, -179.5418, -0.0735, 90.1237]` | `(178, 143)` |
| **2** | 右上 | `P1`（托盘点2） | `[236.9248, -40.7250, -23.8000, -179.8418, -0.0730, 90.1241]` | `(271, 143)` |
| **3** | 左中 | `mid(P2, P3)` | `[277.4055, -1.3954, -23.8000, -179.5418, -0.0736, 90.1237]` | `(178, 238)` |
| **4** | 右中 | `mid(P1, P4)` | `[237.3747, -0.8867, -23.8000, -179.5418, -0.0736, 90.1237]` | `(271, 238)` |
| **5** | 左下 | `P3`（托盘点1） | `[277.8871, 38.6520, -23.8000, -179.5418, -0.0736, 90.1237]` | `(178, 333)` |
| **6** | 右下 | `P4`（托盘点4） | `[237.8245, 38.9516, -23.8000, -179.5418, -0.0736, 90.1238]` | `(271, 333)` |

---

## 5. 离线回归测试与开发验收方法

```powershell
# 1) 静态语法检查（零真机接触）
python3.13 -m py_compile load_tray.py pick_by_color.py test_p10_jam_vlm.py test_tray_vlm.py test_d405.py

# 2) 离线模拟全流程空跑（验证并行配额锁、软限位、混合选色、P10卡料自恢复、Phase 2闭环）
python3.13 load_tray.py --count 6 --interactive-sort --mode dry-run `
  --mock-slots '{"1":"蓝","2":"红","3":"白","4":"绿","5":"蓝","6":"白"}' `
  --mock-inputs "先回收蓝色，再回收红色;全部清空" `
  --mock-p10-jam 2 --mock-p10-jam-rechecks 1

# 3) 离线模拟 Phase 2 漏吸重试与熔断分支
python3.13 pick_by_color.py --color 蓝 --mode dry-run `
  --mock-slots '{"1":"蓝","2":"红","3":"白","4":"绿","5":"蓝","6":"白"}' `
  --mock-verify-slots '{"1":"空","2":"红","3":"白","4":"绿","5":"蓝","6":"白"}' `
  --mock-verify-slots '{"1":"空","2":"红","3":"白","4":"绿","5":"空","6":"白"}'

# 4) P10 卡料检测 9 张对照图离线批量回归（要求 9/9 全对、零漏报、零误报）
python3.13 test_p10_jam_vlm.py

# 5) 托盘 SoM 标注与本地 VLM 单图识别离线验证
python3.13 test_tray_vlm.py
```

### 排查残留进程命令（严禁一键查杀全部 Python）

```powershell
Get-CimInstance Win32_Process -Filter "name like 'python%'" | Select-Object ProcessId, CommandLine
# 核对命令行后，仅精准终止控制脚本对应的 PID（保留监听 8000 端口的本地 VLM 进程）
Stop-Process -Id <目标PID>
```

---

## 6. 已知代码级待清理微项（留待模块化重构一并处理）

1. `pick_by_color.py`（`build_som_image` docstring）与 `test_tray_vlm.py` 注释仍写“亮绿色”，实际生效配置与提示词均为洋红色 `[255, 0, 255]`。
2. `config/config.json` 中 `p8_check.ref_normal_dir` / `ref_jammed_dir` 指向 `images/p8_ref/{normal,jammed}`，实盘对照图存放于 `images/{normal,jammed}`（`test_p10_jam_vlm.py` 已内置回退兼容）。
3. 部分 `.get()` 代码回退默认值（如 `post_drop_dwell_sec=0.60`、`tray_post_release_sec=0.35`、`parallel_prefeed_delay_sec=0.5`）与 `config/config.json` 生效值（`0.4`、`0.2`、`0.0`）存在历史差异，后续重构时可统一收口。
