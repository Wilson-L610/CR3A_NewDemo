# -*- coding: utf-8 -*-
"""
CR3A 单臂 + D405 + 本地 Qwen3-VL-4B 按颜色抓取回 P8 存料桶主控脚本（越疆 V4 SDK）

运行示例：
  python3.13 pick_by_color.py --color "把蓝色的拿回存料桶" --mode dry-run
  python3.13 pick_by_color.py --color 红色 --mode hover-only
  python3.13 pick_by_color.py --color 白色 --mode real
"""
import argparse
import gc
import json
import math
import re
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

# 强制实时行缓冲输出，避免日志在后台管道中长时间积压
for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        try:
            _stream.reconfigure(line_buffering=True)
        except Exception:
            pass

# 强制绕过系统代理，避免本机代理软件拦截 127.0.0.1 回环请求
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

BASE_DIR = Path(__file__).resolve().parent
SDK_DIR = BASE_DIR / "sdk"
DEFAULT_CONFIG_PATH = BASE_DIR / "config" / "config.json"
IMAGES_DIR = BASE_DIR / "images"
DEBUG_SOM_PATH = IMAGES_DIR / "debug_som.jpg"
DEBUG_P10_CHECK_PATH = IMAGES_DIR / "debug_p10_check.jpg"

# 代码层硬性安全上限（即使配置文件被误改也会在此拦截）
HARD_MAX_SPEED_FACTOR = 100
HARD_MAX_BLOW_PULSE_SEC = 3.0
HARD_MAX_RETRIES_PER_SLOT = 1
HARD_MAX_LOAD_COUNT = 6

if str(SDK_DIR) not in sys.path:
    sys.path.insert(0, str(SDK_DIR))

from dobot_api import DobotApiDashboard  # noqa: E402


class SafetyError(RuntimeError):
    """软限位或安全参数校验失败。"""


class RobotCommandError(RuntimeError):
    """机械臂指令返回错误或处于报警/碰撞状态。"""


class TubeJamError(RuntimeError):
    """P10 料筒口视觉检测到圆块卡料，已触发蜂鸣器(DO 5)与红灯(DO 8)并原地停机。"""

    def __init__(
        self,
        message: str,
        slot_id: Optional[str] = None,
        reason: str = "",
        raw_img: Optional[Path] = None,
        roi_img: Optional[Path] = None,
        elapsed_sec: float = 0.0,
    ):
        super().__init__(message)
        self.slot_id = slot_id
        self.reason = reason
        self.raw_img = raw_img
        self.roi_img = roi_img
        self.elapsed_sec = elapsed_sec


def load_config(config_path: Path) -> dict:
    if not config_path.is_file():
        raise FileNotFoundError(f"配置文件不存在: {config_path}")
    with config_path.open("r", encoding="utf-8") as f:
        cfg = json.load(f)

    # 校验代码层硬性安全上限
    max_speed = int(cfg["robot"].get("max_speed_factor", HARD_MAX_SPEED_FACTOR))
    if not (1 <= max_speed <= HARD_MAX_SPEED_FACTOR):
        raise SafetyError(
            f"速度上限 max_speed_factor={max_speed} 超出代码硬上限 [1, {HARD_MAX_SPEED_FACTOR}]"
        )
    speed_factor = int(cfg["robot"]["speed_factor"])
    if not (1 <= speed_factor <= max_speed):
        raise SafetyError(
            f"速度比例 speed_factor={speed_factor} 超出允许范围 [1, {max_speed}]"
        )

    place_speed = cfg["robot"].get("place_speed_factor")
    if place_speed is not None:
        place_speed = int(place_speed)
        if not (1 <= place_speed <= max_speed):
            raise SafetyError(
                f"放料末段速度 place_speed_factor={place_speed} 超出允许范围 [1, {max_speed}]"
            )

    drop_settle = float(cfg["safety"].get("drop_settle_sec", 0.0))
    if drop_settle < 0.0:
        raise SafetyError(f"放料消抖时长 drop_settle_sec={drop_settle}s 不能为负数")
    post_drop_dwell = float(cfg["safety"].get("post_drop_dwell_sec", 0.0))
    if post_drop_dwell < 0.0:
        raise SafetyError(f"放料后静止等待时长 post_drop_dwell_sec={post_drop_dwell}s 不能为负数")
    p8_pos_tol = float(cfg["safety"].get("p8_sync_pos_tol_mm", 0.5))
    p8_still_tol = float(cfg["safety"].get("p8_sync_still_tol_mm", 0.15))
    p8_hits = int(cfg["safety"].get("p8_sync_stable_hits", 3))
    if p8_pos_tol <= 0.0 or p8_still_tol <= 0.0 or p8_hits < 1:
        raise SafetyError(
            f"P8 静止同步参数非法: pos_tol={p8_pos_tol}, still_tol={p8_still_tol}, hits={p8_hits}"
        )

    valve_switch_gap = float(cfg["safety"].get("valve_switch_gap_sec", 0.05))
    if valve_switch_gap < 0.0 or valve_switch_gap > 1.0:
        raise SafetyError(
            f"吸气/放气换向间隔 valve_switch_gap_sec={valve_switch_gap}s 超出允许范围 [0, 1.0]s"
        )

    blow_sec = float(cfg["safety"]["blow_pulse_sec"])
    if not (0.0 <= blow_sec <= HARD_MAX_BLOW_PULSE_SEC):
        raise SafetyError(
            f"放气/破真空时长 blow_pulse_sec={blow_sec}s 超出代码硬上限 [0, {HARD_MAX_BLOW_PULSE_SEC}]s"
        )

    p8_check_cfg = cfg.get("p8_check")
    if p8_check_cfg is not None:
        if float(p8_check_cfg.get("settle_sec", 0.5)) < 0.0:
            raise SafetyError("p8_check.settle_sec 不能为负数")
        if float(p8_check_cfg.get("jam_buzzer_sec", 2.0)) < 0.0:
            raise SafetyError("p8_check.jam_buzzer_sec 不能为负数")
        if float(p8_check_cfg.get("jam_recheck_interval_sec", 5.0)) <= 0.0:
            raise SafetyError("p8_check.jam_recheck_interval_sec 必须大于 0")
        if int(p8_check_cfg.get("jam_max_recheck_rounds", 0)) < 0:
            raise SafetyError("p8_check.jam_max_recheck_rounds 不能为负数")
        if int(p8_check_cfg.get("min_ring_white_px", 600)) < 0:
            raise SafetyError("p8_check.min_ring_white_px 不能为负数")
        if not (0 <= int(p8_check_cfg.get("min_ring_sectors", 4)) <= 8):
            raise SafetyError("p8_check.min_ring_sectors 必须在 [0, 8] 范围内")
        roi_box = p8_check_cfg.get("roi_box")
        if roi_box is not None:
            if len(roi_box) != 4 or roi_box[2] <= roi_box[0] or roi_box[3] <= roi_box[1]:
                raise SafetyError(f"p8_check.roi_box 配置非法: {roi_box}")
        if p8_check_cfg.get("enabled", False):
            pose_name = str(p8_check_cfg.get("pose_name", "P10"))
            if pose_name not in cfg.get("poses", {}):
                raise SafetyError(f"p8_check 已启用但 poses 中缺少拍照点 {pose_name}")

    cl_cfg = cfg.get("closed_loop", {})
    max_retries = int(cl_cfg.get("max_retries_per_slot", 1))
    if not (0 <= max_retries <= HARD_MAX_RETRIES_PER_SLOT):
        raise SafetyError(
            f"单槽最大重试次数 max_retries_per_slot={max_retries} 超出代码硬上限 [0, {HARD_MAX_RETRIES_PER_SLOT}]"
        )
    retry_suction = cl_cfg.get("retry_suction_hold_sec")
    if retry_suction is not None and float(retry_suction) < 0.0:
        raise SafetyError(
            f"重试吸稳时长 retry_suction_hold_sec={retry_suction}s 不能为负数"
        )

    feeder_cfg = cfg.get("feeder")
    if feeder_cfg is not None:
        max_batch = int(feeder_cfg.get("max_batch_count", HARD_MAX_LOAD_COUNT))
        if not (1 <= max_batch <= HARD_MAX_LOAD_COUNT):
            raise SafetyError(
                f"单批装盘上限 max_batch_count={max_batch} 超出代码硬上限 [1, {HARD_MAX_LOAD_COUNT}]"
            )
        tray_blow = float(feeder_cfg.get("tray_place_blow_sec", 1.0))
        if not (0.0 <= tray_blow <= HARD_MAX_BLOW_PULSE_SEC):
            raise SafetyError(
                f"装盘放料放气时长 tray_place_blow_sec={tray_blow}s 超出代码硬上限 [0, {HARD_MAX_BLOW_PULSE_SEC}]s"
            )
        tray_post_release = float(feeder_cfg.get("tray_post_release_sec", 0.0))
        if tray_post_release < 0.0:
            raise SafetyError(
                f"装盘放料后静止等待时长 tray_post_release_sec={tray_post_release}s 不能为负数"
            )
        for key in ("pusher_limit_timeout_sec", "belt_travel_timeout_sec", "belt_sweep_timeout_sec"):
            val = float(feeder_cfg.get(key, 6.0))
            if val <= 0.0:
                raise SafetyError(f"feeder.{key}={val}s 必须大于 0")
        prefeed_delay = float(feeder_cfg.get("parallel_prefeed_delay_sec", 0.5))
        if prefeed_delay < 0.0:
            raise SafetyError(
                f"并行预供料延时 parallel_prefeed_delay_sec={prefeed_delay}s 不能为负数"
            )

    return cfg


def check_soft_limits(pose: List[float], soft_limits: dict, label: str = "") -> None:
    """所有目标坐标下发前必须通过的 User 4 软限位守卫。"""
    if len(pose) != 6 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pose):
        raise SafetyError(f"[{label}] 非法位姿数据: {pose}")

    x, y, z = float(pose[0]), float(pose[1]), float(pose[2])
    x_min, x_max = soft_limits["x"]
    y_min, y_max = soft_limits["y"]
    z_min, z_max = soft_limits["z"]

    violations = []
    if not (x_min <= x <= x_max):
        violations.append(f"X={x:.4f} 越界 [{x_min}, {x_max}]")
    if not (y_min <= y <= y_max):
        violations.append(f"Y={y:.4f} 越界 [{y_min}, {y_max}]")
    if not (z_min <= z <= z_max):
        violations.append(f"Z={z:.4f} 越界 [{z_min}, {z_max}]")

    if violations:
        raise SafetyError(
            f"软限位拦截 [{label}] pose={fmt_pose(pose)} -> {'; '.join(violations)}"
        )


def fmt_pose(pose: List[float]) -> str:
    return "[" + ", ".join(f"{v:.4f}" for v in pose) + "]"


# -------------------- 开放式颜色解析 --------------------

COLOR_ALIASES = {
    "红": ["红色", "红", "red"],
    "蓝": ["蓝色", "蓝", "blue"],
    "白": ["白色", "白", "white"],
    "绿": ["绿色", "绿", "green"],
    "黄": ["黄色", "黄", "yellow"],
    "橙": ["橙色", "橘色", "桔色", "橙", "橘", "orange"],
    "紫": ["紫色", "紫", "purple", "violet"],
    "粉": ["粉色", "粉红", "粉", "pink"],
    "棕": ["棕色", "褐色", "咖啡色", "棕", "褐", "brown"],
    "灰": ["灰色", "灰", "gray", "grey"],
    "黑": ["黑色", "黑", "black"],
    "青": ["青色", "青", "cyan"],
    "金": ["金色", "金", "gold"],
    "银": ["银色", "银", "silver"],
}


def parse_target_color(text: str) -> str:
    """开放式颜色解析：支持任意常见中英文颜色及自然语言提取，不用固定白名单拦截新颜色。"""
    raw = text.strip()
    if not raw:
        raise ValueError("颜色指令不能为空")
    lowered = raw.lower()
    for canonical, keywords in COLOR_ALIASES.items():
        for kw in keywords:
            if kw in lowered:
                return canonical

    # 开放式自然语言兜底：提取“XX色”（如“把青色的抓走” -> “青”）
    m = re.search(r"([\u4e00-\u9fff]{1,2})色", raw)
    if m:
        return m.group(1)

    # 若用户直接传入短颜色词（如“青”“玫红”），去尾“色”直接放行
    stripped = re.sub(r"色$", "", raw)
    if stripped:
        return stripped
    raise ValueError(f"无法从指令 '{text}' 中解析出目标颜色")


def normalize_slot_color(raw: str) -> str:
    s = str(raw).strip()
    lowered = s.lower()
    if not s or any(k in lowered for k in ["空", "无", "empty", "none", "null"]):
        return "空"
    for canonical, keywords in COLOR_ALIASES.items():
        for kw in keywords:
            if kw in lowered:
                return canonical
    return re.sub(r"色$", "", s) or s


_EXIT_WORDS = {"q", "quit", "exit", "退出", "结束", "停止", "取消", "不还", "不用", "n", "no"}
_REST_ALL_WORDS = ("全部", "全清", "清空", "所有", "其余", "剩余", "剩下", "all", "rest", "other")
_GENERIC_COLOR_WORDS = {
    "颜", "各", "单", "多", "同", "全", "所有", "其余", "剩余", "剩下",
    "目标", "什么", "哪种", "哪", "本", "原", "混", "杂", "这", "那", "一", "两", "几",
}


def parse_color_sequence(
    text: str,
    available_colors: Optional[List[str]] = None,
) -> Tuple[List[str], bool]:
    """
    解析交互式或命令行多色顺序指令（支持单色、逗号/空格序列、自然语言顺序及“全部/其余”）。
    返回 (颜色顺序列表, 是否退出)。若 available_colors 为 None 且包含“全部/其余”，则追加 "其余" 占位符。
    """
    raw = text.strip()
    if not raw:
        return [], False
    lowered = raw.lower()
    if lowered in _EXIT_WORDS:
        return [], True

    # 按关键字长度降序，从左到右扫描避免短词误切长词（如 "粉红" 不拆成 "粉"+"红"）
    kw_pairs: List[Tuple[str, str]] = []
    if available_colors:
        for c in available_colors:
            if c and c != "空":
                cl = c.lower()
                kw_pairs.append((cl, c))
                if not cl.isascii() and not cl.endswith("色"):
                    kw_pairs.append((cl + "色", c))
    for canonical, keywords in COLOR_ALIASES.items():
        for kw in keywords:
            kw_pairs.append((kw.lower(), canonical))
    kw_pairs.sort(key=lambda item: len(item[0]), reverse=True)

    found: List[Tuple[int, str]] = []
    occupied = [False] * len(lowered)

    i = 0
    while i < len(lowered):
        matched = False
        for kw, canonical in kw_pairs:
            end = i + len(kw)
            if lowered.startswith(kw, i):
                # 英文颜色词要求前后非字母，避免 "ordered" 误匹配 "red"
                if kw.isascii():
                    prev_ok = (i == 0) or (not lowered[i - 1].isalpha())
                    next_ok = (end == len(lowered)) or (not lowered[end].isalpha())
                    if not (prev_ok and next_ok):
                        continue
                found.append((i, canonical))
                for pos in range(i, end):
                    occupied[pos] = True
                i = end
                matched = True
                break
        if not matched:
            i += 1

    # 开放式自然语言兜底：识别未在内置别名表中的 “XX色”（如 “先拿青色再拿玫红色”）
    for m in re.finditer(r"([\u4e00-\u9fff]{1,2})色", raw):
        if any(occupied[pos] for pos in range(m.start(), m.end())):
            continue
        word = m.group(1)
        if word in _GENERIC_COLOR_WORDS or word.endswith(("颜", "种", "哪")):
            continue
        found.append((m.start(), word))

    found.sort(key=lambda item: item[0])
    ordered: List[str] = []
    for _, color in found:
        if color not in ordered:
            ordered.append(color)

    has_rest_all = any(
        (re.search(rf"\b{re.escape(w)}\b", lowered) is not None) if w.isascii() else (w in raw)
        for w in _REST_ALL_WORDS
    )
    if has_rest_all:
        if available_colors is not None:
            for c in available_colors:
                if c != "空" and c not in ordered:
                    ordered.append(c)
        elif "其余" not in ordered:
            ordered.append("其余")

    # 若用户仅以分隔符输入了非常规新颜色短词（如 "玫红, 琥珀"），逐段兜底解析
    if not ordered and not has_rest_all:
        parts = [p.strip() for p in re.split(r"[,，、;；\s\->]+", raw) if p.strip()]
        if parts and all(len(p) <= 4 for p in parts):
            for p in parts:
                c = re.sub(r"色$", "", p)
                if c and c not in _EXIT_WORDS and c not in ordered:
                    ordered.append(c)

    return ordered, False


def parse_pick_plan(
    text: str,
    current_slots: Dict[str, str],
) -> Tuple[List[Tuple[str, str]], bool, List[str]]:
    """
    解析精确槽号级 / 颜色级 / 混合顺序回收指令。
    支持示例：
      - 精确槽号+颜色混合：'6蓝3蓝5白4白绿红'、'先拿6号再拿3号然后拿白色'
      - 纯槽号顺序：'6,3,5,4,2,1'、'槽6 槽3 槽1'、'654321'
      - 纯颜色顺序：'先拿白色'、'蓝红绿'、'全部'
    返回 ([(slot_id, actual_color), ...], is_exit, warnings)。
    """
    raw = text.strip()
    if not raw:
        return [], False, []
    lowered = raw.lower()
    if lowered in _EXIT_WORDS:
        return [], True, []

    avail_colors, _ = summarize_tray_slots(current_slots)
    kw_pairs: List[Tuple[str, str]] = []
    for c in avail_colors:
        if c and c != "空":
            cl = c.lower()
            kw_pairs.append((cl, c))
            if not cl.isascii() and not cl.endswith("色"):
                kw_pairs.append((cl + "色", c))
    for canonical, keywords in COLOR_ALIASES.items():
        for kw in keywords:
            kw_pairs.append((kw.lower(), canonical))
    kw_pairs.sort(key=lambda item: len(item[0]), reverse=True)

    def _match_color_at(pos: int) -> Tuple[Optional[str], int]:
        for kw, canonical in kw_pairs:
            end = pos + len(kw)
            if lowered.startswith(kw, pos):
                if kw.isascii():
                    prev_ok = (pos == 0) or (not lowered[pos - 1].isalpha())
                    next_ok = (end == len(lowered)) or (not lowered[end].isalpha())
                    if not (prev_ok and next_ok):
                        continue
                return canonical, end
        m_open = re.match(r"([\u4e00-\u9fff]{1,2})色", raw[pos:])
        if m_open:
            word = m_open.group(1)
            # 若第 2 个字本身就是已知颜色词（如“拿白色”中的“白色”），让外层循环前进到下一个字再匹配已知色
            if len(word) == 2 and any(lowered.startswith(kw, pos + 1) for kw, _ in kw_pairs):
                return None, pos
            if word not in _GENERIC_COLOR_WORDS and not word.endswith(("颜", "种", "哪")):
                return word, pos + m_open.end()
        return None, pos

    # 顺序扫描 token：('slot', slot_id, optional_color) 或 ('color', color_name, None)
    # 同时支持阿拉伯数字 1~6 与中文数字 一~六（如“六号”“一白”“5蓝”）
    _cn_digit_map = {"一": "1", "二": "2", "三": "3", "四": "4", "五": "5", "六": "6"}
    tokens: List[Tuple[str, str, Optional[str]]] = []
    i = 0
    n = len(raw)
    slot_re = re.compile(r"(?:槽\s*)?([1-6一二三四五六])(?:号槽?|槽)?")

    while i < n:
        # 1. 优先匹配槽号（可带前缀“槽”、后缀“号/槽”以及紧随其后的颜色标签，如 6蓝 / 六号 / 一白 / 槽6蓝）
        m_slot = slot_re.match(raw, i)
        if m_slot:
            raw_digit = m_slot.group(1)
            sid = _cn_digit_map.get(raw_digit, raw_digit)
            next_i = m_slot.end()
            j = next_i
            while j < n and raw[j].isspace():
                j += 1
            opt_color, after_c = _match_color_at(j)
            # 若紧跟的颜色与该槽实际颜色一致，则作为该槽的标注一起消费；
            # 若紧跟的颜色与该槽实际颜色不一致但托盘其他槽有该颜色（例如“六号红色”中6号是蓝、4号是红），
            # 则仅消费槽号，让后续颜色词独立解析为下一个目标色！
            actual_slot_col = current_slots.get(sid, "空")
            if opt_color is not None and (opt_color == actual_slot_col or opt_color not in avail_colors):
                tokens.append(("slot", sid, opt_color))
                i = after_c
            else:
                tokens.append(("slot", sid, None))
                i = next_i
            continue

        # 2. 匹配纯颜色词（如 绿 / 红 / 白色 / blue）
        col, after_c = _match_color_at(i)
        if col is not None:
            tokens.append(("color", col, None))
            i = after_c
            continue

        i += 1

    has_rest_all = any(
        (re.search(rf"\b{re.escape(w)}\b", lowered) is not None) if w.isascii() else (w in raw)
        for w in _REST_ALL_WORDS
    )

    # 统计每个纯颜色 token 在指令中出现的次数：
    # - 某颜色只出现 1 次（如“先拿白色”“蓝红绿”）：一次性回收该颜色当前全部剩余槽位；
    # - 某颜色被用户显式拆开重复提及 >=2 次（如“一红6蓝3蓝白绿白”中的两次“白”）：
    #   每次按顺序各取 1 颗，严格还原用户指定的交叉穿插顺序！
    color_token_counts: Dict[str, int] = {}
    for kind, val, _ in tokens:
        if kind == "color":
            color_token_counts[val] = color_token_counts.get(val, 0) + 1

    plan: List[Tuple[str, str]] = []
    picked_set = set()
    warnings: List[str] = []

    for kind, val, opt_color in tokens:
        if kind == "slot":
            sid = val
            if sid in picked_set:
                continue
            actual = current_slots.get(sid, "空")
            if actual == "空":
                warnings.append(f"槽 {sid} 当前为空，已跳过")
                continue
            if opt_color is not None and opt_color != actual:
                warnings.append(f"槽 {sid} 识别为【{actual}】（输入标注为【{opt_color}】），按槽 {sid} 实际物料【{actual}】回收")
            plan.append((sid, actual))
            picked_set.add(sid)
        else:
            color = val
            matched = [
                str(idx) for idx in range(1, 7)
                if current_slots.get(str(idx), "空") == color and str(idx) not in picked_set
            ]
            if not matched:
                # 若该颜色已在前面通过显式槽号或前次颜色词排完则不重复告警
                if not any(c == color for _, c in plan):
                    warnings.append(f"托盘当前无剩余【{color}】物料，已跳过")
                continue
            if color_token_counts.get(color, 1) >= 2:
                # 重复提及该颜色：本次仅按序取 1 颗，留出后续颗给后面的同名颜色位
                sid = matched[0]
                plan.append((sid, color))
                picked_set.add(sid)
            else:
                for sid in matched:
                    plan.append((sid, color))
                    picked_set.add(sid)

    if has_rest_all:
        for idx in range(1, 7):
            sid = str(idx)
            actual = current_slots.get(sid, "空")
            if actual != "空" and sid not in picked_set:
                plan.append((sid, actual))
                picked_set.add(sid)

    return plan, False, warnings


def group_pick_plan_by_color(plan: List[Tuple[str, str]]) -> List[Tuple[str, List[str]]]:
    """将有序的 (slot_id, color) 计划按连续同色分组，严格保持槽号顺序。"""
    groups: List[Tuple[str, List[str]]] = []
    for sid, color in plan:
        if groups and groups[-1][0] == color:
            groups[-1][1].append(sid)
        else:
            groups.append((color, [sid]))
    return groups


def summarize_tray_slots(slots: Dict[str, str]) -> Tuple[List[str], str]:
    """汇总托盘剩余非空颜色顺序及易读统计文本。"""
    color_to_sids: Dict[str, List[str]] = {}
    total_parts = 0
    for sid in [str(i) for i in range(1, 7)]:
        c = slots[sid]
        if c != "空":
            total_parts += 1
            color_to_sids.setdefault(c, []).append(sid)
    avail_colors = list(color_to_sids.keys())
    if total_parts == 0:
        return [], "当前托盘已全部清空（0 颗物料）。"
    parts_desc = "、".join(
        f"{c}×{len(sids)}(槽{','.join(sids)})" for c, sids in color_to_sids.items()
    )
    return avail_colors, f"当前托盘剩余物料共 {total_parts} 颗：{parts_desc}"


# -------------------- D405 无头拍照 & VLM Set-of-Mark --------------------

def check_vlm_health(vlm_cfg: dict) -> dict:
    url = vlm_cfg["health_url"]
    req = urllib.request.Request(url, method="GET")
    try:
        with _NO_PROXY_OPENER.open(req, timeout=5) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, ConnectionRefusedError, TimeoutError, OSError) as exc:
        raise ConnectionError(
            f"无法连接本地 Qwen3-VL 服务（{url}），请先启动 8000 端口服务（双击桌面“启动 Qwen-VL 8000 服务.bat”或运行 qwen_vl_server.py）。详情: {exc}"
        ) from None
    if data.get("status") != "ok":
        raise RuntimeError(f"VLM 健康检查异常: {data}")
    return data


def capture_d405_headless(camera_cfg: dict, save_dir: Path, tag: str = "") -> Path:
    """无头抓取 1 帧 D405 彩图：丢弃前 N 帧预热帧，强制 stop + 释放句柄，遇短暂 busy/UVC 抖动自动重试最多 4 次。"""
    import pyrealsense2 as rs

    save_dir.mkdir(parents=True, exist_ok=True)
    width = int(camera_cfg["width"])
    height = int(camera_cfg["height"])
    fps = int(camera_cfg["fps"])
    warmup = int(camera_cfg["warmup_frames"])

    last_exc: Optional[Exception] = None
    max_attempts = 4
    for attempt in range(1, max_attempts + 1):
        pipeline = rs.pipeline()
        rs_cfg = rs.config()
        rs_cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        started = False
        frames = None
        color_frame = None
        try:
            pipeline.start(rs_cfg)
            started = True
            for _ in range(warmup + 1):
                frames = pipeline.wait_for_frames(timeout_ms=5000)
                frame = frames.get_color_frame()
                if frame:
                    color_frame = frame
            if color_frame is None:
                raise RuntimeError("D405 未能采集到有效彩色帧")

            color_img = np.asanyarray(color_frame.get_data()).copy()
            suffix = f"_{tag}" if tag else ""
            out_path = save_dir / f"d405_{time.strftime('%Y%m%d_%H%M%S')}{suffix}.jpg"
            if not cv2.imwrite(str(out_path), color_img):
                raise RuntimeError(f"保存 D405 图片失败: {out_path}")
            return out_path.resolve()
        except Exception as exc:
            last_exc = exc
            msg = str(exc).lower()
            is_transient = any(
                k in msg
                for k in (
                    "busy", "resource", "occupied", "in use",
                    "frame didn't arrive", "power state", "uvc", "device",
                )
            )
            if attempt < max_attempts and is_transient:
                print(
                    f"[D405] 相机短暂占用/USB 抖动（第 {attempt}/{max_attempts} 次：{exc}），等待 1.0s 后自动重试 ...",
                    flush=True,
                )
                time.sleep(1.0)
                continue
            raise
        finally:
            color_frame = None
            frames = None
            if started:
                try:
                    pipeline.stop()
                except Exception:
                    pass
            pipeline = None
            rs_cfg = None
            gc.collect()

    raise RuntimeError(f"D405 拍照重试 {max_attempts} 次后仍失败: {last_exc}")


def get_latest_raw_image(images_dir: Path) -> Path:
    excluded = {DEBUG_SOM_PATH.name, DEBUG_P10_CHECK_PATH.name}
    jpgs = sorted(
        (
            p for p in images_dir.glob("*.jpg")
            if p.name not in excluded and "p10_check" not in p.name and "p10_recheck" not in p.name
        ),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not jpgs:
        raise FileNotFoundError(f"{images_dir} 中没有可用的原始托盘照片")
    return jpgs[0].resolve()


def build_som_image(src_path: Path, dst_path: Path, som_cfg: dict) -> Path:
    """复用已验证 6/6 全对的裁剪 + 亮绿色 Set-of-Mark 1~6 标注逻辑。"""
    img = cv2.imread(str(src_path))
    if img is None:
        raise RuntimeError(f"无法读取图片: {src_path}")

    x1, y1, x2, y2 = som_cfg["crop_box"]
    r = int(som_cfg["slot_radius"])
    color = tuple(int(c) for c in som_cfg["color_bgr"])

    crop = img[y1:y2, x1:x2].copy()

    for slot_id, (cx, cy) in som_cfg["slots"].items():
        rx, ry = int(cx) - x1, int(cy) - y1
        cv2.rectangle(crop, (rx - r, ry - r), (rx + r, ry + r), color, 2)
        label_pos = (rx - r + 4, ry - r + 18)
        cv2.putText(
            crop, str(slot_id), label_pos, cv2.FONT_HERSHEY_SIMPLEX,
            0.65, (0, 0, 0), 4, cv2.LINE_AA,
        )
        cv2.putText(
            crop, str(slot_id), label_pos, cv2.FONT_HERSHEY_SIMPLEX,
            0.65, color, 2, cv2.LINE_AA,
        )

    dst_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(dst_path), crop):
        raise RuntimeError(f"保存标注图失败: {dst_path}")
    return dst_path.resolve()


def parse_vlm_slots(answer_text: str) -> Dict[str, str]:
    cleaned = answer_text.strip()
    cleaned = re.sub(r"^```(?:json)?\s*", "", cleaned)
    cleaned = re.sub(r"\s*```$", "", cleaned)

    match = re.search(r"\{.*\}", cleaned, re.DOTALL)
    if not match:
        raise ValueError(f"VLM 输出中未找到有效 JSON: {answer_text}")

    obj = json.loads(match.group(0))
    slots_raw = obj.get("slots", obj)
    slots: Dict[str, str] = {}
    for i in range(1, 7):
        key = str(i)
        if key not in slots_raw:
            raise ValueError(f"VLM JSON 缺少槽位 {key}: {obj}")
        slots[key] = normalize_slot_color(slots_raw[key])
    return slots


def recognize_tray_slots(raw_img_path: Path, cfg: dict) -> Tuple[Dict[str, str], Path, float]:
    som_path = build_som_image(raw_img_path, DEBUG_SOM_PATH, cfg["som"])
    prompt = (
        "这张图片已经裁剪出黑色托盘的 6 个圆形凹槽，并用洋红色方框和左上角数字标出了 1 到 6 号槽位。"
        "每个洋红色方框内的圆形凹槽里，要么放有一个圆形物料（请直接识别其实际可见颜色，如红、白、蓝、绿、黄、橙、紫、黑等），要么为空（深黑色空圆槽）。\n"
        "请严格依据每个洋红色方框左上角标注的数字 1~6，逐个判断框内圆槽的真实颜色或是否为空，不要局限于固定几种颜色。\n"
        "只输出严格 JSON 格式，不要输出多余解释或 Markdown 代码块，颜色用简洁中文单字或词（空槽填 空），格式如下：\n"
        '{"layout": "3x2", "slots": {"1": "空或颜色", "2": "空或颜色", "3": "空或颜色", "4": "空或颜色", "5": "空或颜色", "6": "空或颜色"}}'
    )
    payload = json.dumps(
        {
            "image": str(som_path),
            "prompt": prompt,
            "max_tokens": int(cfg["vlm"]["max_tokens"]),
        },
        ensure_ascii=False,
    ).encode("utf-8")

    req = urllib.request.Request(
        cfg["vlm"]["infer_url"],
        data=payload,
        headers={"Content-Type": "application/json; charset=utf-8"},
        method="POST",
    )
    try:
        with _NO_PROXY_OPENER.open(req, timeout=int(cfg["vlm"]["timeout_sec"])) as resp:
            res = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, ConnectionRefusedError, TimeoutError, OSError) as exc:
        raise ConnectionError(
            f"调用本地 Qwen3-VL 推理接口失败（{cfg['vlm']['infer_url']}），请确认 8000 端口服务在线。详情: {exc}"
        ) from None

    slots = parse_vlm_slots(res["answer"])
    elapsed = float(res.get("elapsed_sec", 0.0))
    return slots, som_path, elapsed


def build_p10_check_image(src_path: Path, dst_path: Path, p8_check_cfg: dict) -> Path:
    """
    构建 P10 (P_check) 颜色无关的透明料筒内部几何轮廓检测图：
    - 在固定 P10 视角下裁剪透明料筒口 ROI，在 CIE-Lab 三通道上提取颜色无关的最大结构梯度；
    - 仅保留料筒内腔核心圆区（r <= inner_mask_radius），滤除筒口外沿反光与背景干扰；
    - 正常落料（任意颜色）因圆块已落入筒内较深处、透视直径明显小于筒口，在内腔形成完整居中圆环轮廓；
    - 筒口卡料（平卡/斜卡/竖卡，任意颜色）因圆块贴近或遮挡筒口，内腔全黑空白或仅有未闭合孤立弧线。
    """
    img = cv2.imread(str(src_path))
    if img is None:
        raise RuntimeError(f"无法读取 P10 卡料检测图片: {src_path}")

    x1, y1, x2, y2 = [int(v) for v in p8_check_cfg.get("roi_box", [195, 125, 435, 365])]
    tcx, tcy = [int(v) for v in p8_check_cfg.get("tube_center", [315, 241])]
    inner_r = int(p8_check_cfg.get("inner_mask_radius", 66))
    grad_thresh = float(p8_check_cfg.get("edge_grad_threshold", 15.0))

    roi = img[y1:y2, x1:x2]
    cx, cy = tcx - x1, tcy - y1

    lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
    grad = np.zeros(roi.shape[:2], dtype=np.float32)
    for ch in range(3):
        blur = cv2.GaussianBlur(lab[:, :, ch], (5, 5), 1.2)
        gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        grad = np.maximum(grad, np.sqrt(gx * gx + gy * gy))

    grad_clean = np.where(grad >= grad_thresh, (grad - grad_thresh) * 6.5, 0.0)
    g_u8 = np.clip(grad_clean, 0, 255).astype(np.uint8)
    g_u8 = cv2.dilate(g_u8, np.ones((3, 3), np.uint8), iterations=1)

    yy, xx = np.ogrid[:roi.shape[0], :roi.shape[1]]
    dist = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
    g_u8[dist > inner_r] = 0

    edge_bgr = cv2.cvtColor(g_u8, cv2.COLOR_GRAY2BGR)
    h, w = edge_bgr.shape[:2]
    cv2.rectangle(edge_bgr, (4, 4), (w - 5, h - 5), (180, 100, 0), 2)

    dst_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(dst_path), edge_bgr):
        raise RuntimeError(f"保存 P10 卡料检测调试图失败: {dst_path}")
    return dst_path.resolve()


def parse_p10_jam_answer(answer_text: str) -> Tuple[bool, str]:
    """解析 Qwen3-VL 对 P10 内腔圆环几何图的输出，返回 (is_jammed, observation_reason)。"""
    cleaned = answer_text.strip()
    matches = re.findall(r"\{[^{}]*\}", cleaned, re.DOTALL)
    if not matches:
        raise ValueError(f"P10 卡料检测 VLM 输出中未找到有效 JSON: {answer_text}")
    obj = json.loads(matches[-1])
    if "has_closed_white_ring" in obj:
        has_ring = bool(obj["has_closed_white_ring"])
        is_jammed = not has_ring
    elif "jammed" in obj:
        is_jammed = bool(obj["jammed"])
    else:
        raise ValueError(f"P10 卡料检测 VLM JSON 缺少判定字段: {obj}")

    obs = re.sub(r"```(?:json)?[\s\S]*?```", "", cleaned)
    obs = re.sub(r"\{[^{}]*\}", "", obs).strip()
    obs = " ".join(obs.splitlines()).strip()
    if not obs:
        obs = str(obj.get("reason", "VLM 几何判定完成"))
    return is_jammed, obs


def _inspect_p10_edge_stats(roi_path: Path, p8_check_cfg: dict) -> Tuple[int, int]:
    """统计 P10 内腔边缘图有效白色像素数与 8 扇区覆盖数，防止 4B VLM 将孤立小光斑误判为圆环。"""
    img = cv2.imread(str(roi_path))
    if img is None:
        return 0, 0
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    inner = gray[8:-8, 8:-8] if min(gray.shape[:2]) > 20 else gray
    mask_w = inner > 80
    white_px = int(np.sum(mask_w))

    x1, y1 = [int(v) for v in p8_check_cfg.get("roi_box", [195, 125, 435, 365])[:2]]
    tcx, tcy = [int(v) for v in p8_check_cfg.get("tube_center", [315, 241])]
    pad = 8 if min(gray.shape[:2]) > 20 else 0
    cx = tcx - x1 - pad
    cy = tcy - y1 - pad

    h, w = inner.shape
    yy, xx = np.ogrid[:h, :w]
    angles = np.arctan2(yy - cy, xx - cx)
    sectors = 0
    for k in range(8):
        a0 = -math.pi + k * (math.pi / 4.0)
        a1 = a0 + (math.pi / 4.0)
        if int(np.sum(mask_w & (angles >= a0) & (angles < a1))) >= 10:
            sectors += 1
    return white_px, sectors


def detect_p8_tube_jam(raw_img_path: Path, cfg: dict) -> Tuple[bool, str, Path, float]:
    """
    在 P10 (P_check) 处执行「几何结构硬校验 + 本地 Qwen3-VL-4B」颜色无关的料筒口卡料判定。
    返回 (is_jammed, reason, debug_roi_path, elapsed_sec)。
    """
    p8_cfg = cfg.get("p8_check", {})
    roi_path = build_p10_check_image(raw_img_path, DEBUG_P10_CHECK_PATH, p8_cfg)

    min_white_px = int(p8_cfg.get("min_ring_white_px", 600))
    min_sectors = int(p8_cfg.get("min_ring_sectors", 4))
    white_px, sectors = _inspect_p10_edge_stats(roi_path, p8_cfg)
    if white_px < min_white_px or sectors < min_sectors:
        reason = (
            f"内腔几乎无圆环轮廓（仅孤立光斑/空白：有效边缘={white_px}px < {min_white_px}，"
            f"扇区覆盖={sectors}/8 < {min_sectors}），判定圆块卡在筒口"
        )
        return True, reason, roi_path, 0.01

    prompt = (
        "请仔细观察这张黑底图（外框为蓝色正方形边框）内部的白色线条：\n"
        "问：黑底正中央是否存在一个【大致围成一圈的完整白色圆形轮廓（像一个字母 O 或圆环，允许边缘局部略模糊或轻微锯齿）】？\n"
        "- 若正中央有一个围成整圈的白色圆环轮廓，请填 true；\n"
        "- 若框内几乎全黑空白、或只有单侧一条弧线/竖线、明显没有围成圆形圈，请填 false。\n"
        "请先用十几个字客观描述蓝色方框内部看到了什么白色图形，再在最后一行输出严格 JSON：\n"
        '{"has_closed_white_ring": true或false}'
    )
    payload = json.dumps(
        {
            "image": str(roi_path),
            "prompt": prompt,
            "max_tokens": int(p8_cfg.get("max_tokens", 128)),
        },
        ensure_ascii=False,
    ).encode("utf-8")

    req = urllib.request.Request(
        cfg["vlm"]["infer_url"],
        data=payload,
        headers={"Content-Type": "application/json; charset=utf-8"},
        method="POST",
    )
    t0 = time.time()
    try:
        with _NO_PROXY_OPENER.open(req, timeout=int(cfg["vlm"]["timeout_sec"])) as resp:
            res = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, ConnectionRefusedError, TimeoutError, OSError) as exc:
        raise ConnectionError(
            f"调用本地 Qwen3-VL 卡料检测接口失败（{cfg['vlm']['infer_url']}），请确认 8000 端口服务在线。详情: {exc}"
        ) from None

    is_jammed, reason = parse_p10_jam_answer(res["answer"])
    elapsed = float(res.get("elapsed_sec", time.time() - t0))
    return is_jammed, reason, roi_path, elapsed


# -------------------- 越疆 V4 SDK 封装 --------------------

class DobotV4Controller:
    """
    基于 sdk/dobot_api.py 真实 V4 接口封装：
    - 统一通过 DobotApiDashboard(ip, 29999) 下发运动、坐标系、速度、IO 指令；
    - V4 Dashboard 无 Sync()，采用解析 commandID + 轮询 RobotMode()==5 & GetCurrentCommandID()>=cmd_id 实现到位同步。
    """

    def __init__(self, cfg: dict, dry_run: bool = False):
        self.cfg = cfg
        self.dry_run = dry_run
        self.robot_cfg = cfg["robot"]
        self.safety_cfg = cfg["safety"]
        self.soft_limits = self.safety_cfg["soft_limits"]
        self.user = int(self.robot_cfg["user"])
        self.tool = int(self.robot_cfg["tool"])
        self.speed_factor = int(self.robot_cfg["speed_factor"])
        self.timeout_sec = float(self.robot_cfg["motion_timeout_sec"])
        self.dashboard: Optional[DobotApiDashboard] = None
        self.holding_part: bool = False
        self._step_idx: int = 0
        self._light_state: Optional[str] = None
        self.buzzer_active: bool = False
        self.blow_active: bool = False
        self.jam_halted: bool = False

    @staticmethod
    def _parse_reply(reply: str) -> Tuple[int, str]:
        if not reply:
            raise RobotCommandError("机械臂返回空响应")
        if "Not Tcp" in reply:
            raise RobotCommandError(f"机械臂未处于 TCP/IP 控制模式: {reply}")
        m = re.match(r"\s*(-?\d+)\s*,\s*\{([^}]*)\}", reply)
        if not m:
            raise RobotCommandError(f"无法解析机械臂响应: {reply}")
        return int(m.group(1)), m.group(2).strip()

    def _log_plan(self, text: str) -> None:
        self._step_idx += 1
        print(f"  [STEP {self._step_idx:02d}] {text}")

    def connect_and_init(self) -> None:
        ip = self.robot_cfg["ip"]
        port = int(self.robot_cfg["dashboard_port"])

        if self.dry_run:
            self._log_plan(f"DobotApiDashboard(ip='{ip}', port={port})")
            self._log_plan("RobotMode() -> 若返回 Not Tcp 则自动调用 RequestControl() 申请 TCP 控制权")
            self._log_plan("ClearError()")
            self._log_plan("RobotMode() -> 若已是 5(使能空闲) 则跳过 EnableRobot()，否则调用 EnableRobot()")
            self._log_plan(f"User({self.user})")
            self._log_plan(f"Tool({self.tool})")
            self._log_plan(f"SpeedFactor({self.speed_factor})  # 硬上限 <= {HARD_MAX_SPEED_FACTOR}")
            self._log_plan("CP(0)  # 强制关闭路径平滑过渡，确保点到点精准停稳")
            self.do_instant(int(self.cfg["io"]["blow_do"]), 0, label="初始化关闭放气阀残留 DO 9=0")
            self.set_buzzer(False, label="初始化清蜂鸣器残留 DO 5=0")
            self.set_stack_light("off")
            return

        print(f"正在连接越疆 CR3A: {ip}:{port} ...")
        self.dashboard = DobotApiDashboard(ip, port)

        mode_probe = self.dashboard.RobotMode()
        if "Not Tcp" in (mode_probe or ""):
            rc_reply = self.dashboard.RequestControl()
            rc_err, _ = self._parse_reply(rc_reply)
            if rc_err != 0:
                raise RobotCommandError(
                    f"RequestControl() 切换 TCP 模式失败，返回: {rc_reply.strip()}（请确认机械臂已下使能且关闭手自动模式）"
                )
            print(f"  [OK] RequestControl() -> {rc_reply.strip()}")
        else:
            print(f"  [OK] 已处于 TCP 控制模式 ({mode_probe.strip()})")

        clear_reply = self.dashboard.ClearError()
        clear_err, _ = self._parse_reply(clear_reply)
        if clear_err != 0:
            raise RobotCommandError(f"ClearError() 失败，返回: {clear_reply}")
        print(f"  [OK] ClearError() -> {clear_reply.strip()}")

        mode_reply = self.dashboard.RobotMode()
        mode_err, mode_body = self._parse_reply(mode_reply)
        if mode_err != 0:
            raise RobotCommandError(f"RobotMode() 查询失败，返回: {mode_reply}")
        cur_mode = int(mode_body)
        if cur_mode == 5:
            print(f"  [OK] 机械臂已处于使能空闲状态 (RobotMode=5)，跳过 EnableRobot()")
        else:
            en_reply = self.dashboard.EnableRobot()
            en_err, _ = self._parse_reply(en_reply)
            if en_err != 0:
                raise RobotCommandError(
                    f"EnableRobot() 失败（当前 RobotMode={cur_mode}），返回: {en_reply}"
                )
            print(f"  [OK] EnableRobot() -> {en_reply.strip()}")

        for name, fn in [
            (f"User({self.user})", lambda: self.dashboard.User(self.user)),
            (f"Tool({self.tool})", lambda: self.dashboard.Tool(self.tool)),
            (f"SpeedFactor({self.speed_factor})", lambda: self.dashboard.SpeedFactor(self.speed_factor)),
            ("CP(0)", lambda: self.dashboard.CP(0)),
        ]:
            reply = fn()
            err, _ = self._parse_reply(reply)
            if err != 0:
                raise RobotCommandError(f"{name} 失败，返回: {reply}")
            print(f"  [OK] {name} -> {reply.strip()}")
        self.do_instant(int(self.cfg["io"]["blow_do"]), 0, label="初始化关闭放气阀残留 DO 9=0")
        self.set_buzzer(False, label="初始化清蜂鸣器残留 DO 5=0")
        self.set_stack_light("off")

    def get_pose(self) -> List[float]:
        if self.dry_run:
            # dry-run 默认假设当前在 P6 位置
            return list(self.cfg["poses"]["P6"])

        reply = self.dashboard.GetPose(user=self.user, tool=self.tool)
        err, body = self._parse_reply(reply)
        if err != 0:
            raise RobotCommandError(f"GetPose(user={self.user}, tool={self.tool}) 失败: {reply}")
        vals = [float(x) for x in body.split(",") if x.strip()]
        if len(vals) != 6:
            raise RobotCommandError(f"GetPose 返回维度异常: {reply}")
        return vals

    def set_stack_light(self, state: str) -> None:
        """统一控制三色灯 DO 6/7/8（green / yellow / red / off）。"""
        io_cfg = self.cfg.get("io", {})
        if not io_cfg.get("enable_stack_light", False):
            return
        if not self.dry_run and self.dashboard is None:
            return
        patterns = {
            "green": (1, 0, 0),
            "yellow": (0, 1, 0),
            "red": (0, 0, 1),
            "off": (0, 0, 0),
        }
        if state not in patterns:
            raise ValueError(f"不支持的三色灯状态: {state}")
        if state == self._light_state:
            return
        g, y, r = patterns[state]
        self.do_instant(int(io_cfg["light_green_do"]), g, label=f"三色灯绿灯->{state}")
        self.do_instant(int(io_cfg["light_yellow_do"]), y, label=f"三色灯黄灯->{state}")
        self.do_instant(int(io_cfg["light_red_do"]), r, label=f"三色灯红灯->{state}")
        self._light_state = state

    def set_buzzer(self, on: bool, label: Optional[str] = None) -> None:
        """控制蜂鸣器 DO 5（1=鸣响报警，0=静音复位；对照 src0.lua.txt 第 112 行核实）。"""
        if not self.dry_run and self.dashboard is None:
            return
        buzzer_do = int(self.cfg.get("io", {}).get("buzzer_do", 5))
        status = 1 if on else 0
        desc = label or (f"打开蜂鸣器报警 DO {buzzer_do}=1" if on else f"关闭蜂鸣器静音 DO {buzzer_do}=0")
        self.do_instant(buzzer_do, status, label=desc)
        self.buzzer_active = on

    def trigger_jam_alarm(self, reason: str = "", buzzer_sec: Optional[float] = 2.0) -> None:
        """
        料筒口堵塞报警：
        - 立即点亮警示灯红灯（DO 8=1，熄灭绿/黄灯）并保持常亮；
        - 蜂鸣器 DO 5 仅短响 buzzer_sec 秒（默认 2.0s）后自动关闭（try...finally 兜底关停）；
        - 机械臂原地停驻在 P10 不动。
        """
        self.jam_halted = True
        self.set_stack_light("red")
        buzzer_do = int(self.cfg.get("io", {}).get("buzzer_do", 5))
        red_do = int(self.cfg.get("io", {}).get("light_red_do", 8))
        if reason:
            print(
                f"  [卡料报警] 警示灯红灯常亮(DO {red_do}=1)，蜂鸣器(DO {buzzer_do})将鸣响 "
                f"{f'{buzzer_sec:.1f}s 后自动关闭' if buzzer_sec is not None else '持续报警'}，"
                f"机械臂原地停驻在 P10：{reason}"
            )

        if buzzer_sec is None:
            self.set_buzzer(True, label=f"P10 检出卡料开启蜂鸣器 DO {buzzer_do}=1")
            return

        dur = float(buzzer_sec)
        if dur > 0.0:
            try:
                self.set_buzzer(True, label=f"P10 检出卡料开启蜂鸣器短响 {dur:.1f}s (DO {buzzer_do}=1)")
                if self.dry_run:
                    self._log_plan(f"sleep({dur:.2f}s)  # 蜂鸣器仅响 {dur:.1f}s 后自动关闭，红灯继续常亮")
                else:
                    time.sleep(dur)
            finally:
                self.set_buzzer(False, label=f"蜂鸣器鸣响 {dur:.1f}s 结束，自动关闭静音 (DO {buzzer_do}=0)")

    def silence_and_reset_alarm(self, move_to_p6: bool = False) -> None:
        """人工清理卡料后的安全复位：关闭蜂鸣器 DO 5=0 与放气阀 DO 9=0，可选高空安全退回 P6 并灭灯。"""
        self.do_instant(int(self.cfg["io"]["blow_do"]), 0, label="人工复位关闭放气阀 DO 9=0")
        self.blow_active = False
        self.set_buzzer(False, label="人工复位关闭蜂鸣器 DO 5=0")
        if move_to_p6:
            self.set_stack_light("yellow")
            self.safe_move_to_p6()
        self.set_stack_light("off")
        self.jam_halted = False

    def switch_to_suction(self, label: str = "切换为真空吸气") -> None:
        """气路切换为吸气：先确保放气阀 DO 9=0 关闭互锁，再开启真空吸气 DO 10=1。"""
        vacuum_do = int(self.cfg["io"]["vacuum_do"])
        blow_do = int(self.cfg["io"]["blow_do"])
        self.do_instant(blow_do, 0, label=f"确保放气阀关闭(DO {blow_do}=0)再吸气")
        self.blow_active = False
        self.do_instant(vacuum_do, 1, label=f"{label} (DO {vacuum_do}=1)")

    def switch_to_release(
        self,
        release_sec: float,
        label: str = "放料",
        switch_gap_sec: Optional[float] = None,
    ) -> None:
        """
        气路切换吸气为放气（对照 src0.lua.txt 托盘/P8 放料时序）：
        1) 关闭真空吸气 DO 10 = 0；
        2) 短暂换向间隔（默认 0.05s）避免吸气/放气电磁阀重叠；
        3) 开启放气阀 DO 9 = 1 并持续 release_sec 秒彻底破真空释放圆块；
        4) try...finally 兜底关闭放气阀 DO 9 = 0，随后置 holding_part = False。
        """
        vacuum_do = int(self.cfg["io"]["vacuum_do"])
        blow_do = int(self.cfg["io"]["blow_do"])
        gap = (
            float(self.safety_cfg.get("valve_switch_gap_sec", 0.05))
            if switch_gap_sec is None
            else float(switch_gap_sec)
        )
        dur = float(release_sec)

        self.do_instant(vacuum_do, 0, label=f"{label}：关闭真空吸气 (DO {vacuum_do}=0)")
        if gap > 0.0:
            if self.dry_run:
                self._log_plan(f"sleep({gap:.3f}s)  # 吸气->放气电磁阀换向间隔")
            else:
                time.sleep(gap)

        if dur > 0.0:
            if self.dry_run:
                self.do_instant(blow_do, 1, label=f"{label}：切换为放气/破真空 (DO {blow_do}=1)")
                self.blow_active = True
                self._log_plan(f"sleep({dur:.2f}s)  # 持续放气确保圆块彻底脱离吸盘（硬上限 <= {HARD_MAX_BLOW_PULSE_SEC:.2f}s）")
                self.do_instant(blow_do, 0, label=f"{label}：关闭放气阀 (DO {blow_do}=0)，随后 holding_part = False")
                self.blow_active = False
            else:
                try:
                    self.do_instant(blow_do, 1, label=f"{label}：切换为放气/破真空 (DO {blow_do}=1, {dur:.2f}s)")
                    self.blow_active = True
                    time.sleep(dur)
                finally:
                    self.do_instant(blow_do, 0, label=f"{label}：关闭放气阀 (DO {blow_do}=0)")
                    self.blow_active = False
        else:
            if self.dry_run:
                self._log_plan(f"{label}：放气时长=0.0s -> 跳过 DO {blow_do}，随后 holding_part = False")
        self.holding_part = False

    def sync(
        self,
        cmd_id: Optional[int],
        label: str = "",
        target_pose: Optional[List[float]] = None,
        pos_tol_mm: float = 1.5,
        still_tol_mm: Optional[float] = None,
        required_hits: int = 2,
    ) -> None:
        if self.dry_run:
            still_note = f" & 相邻位移<={still_tol_mm:.2f}mm x{required_hits}" if still_tol_mm is not None else ""
            self._log_plan(
                f"Sync(V4同步轮询 GetCurrentCommandID>={cmd_id or 'cmd_id'} & RobotMode==5 & 坐标误差<={pos_tol_mm:.2f}mm{still_note})  # {label}"
            )
            return

        t0 = time.time()
        stable_hits = 0
        prev_pose: Optional[List[float]] = None
        while True:
            # 先读 GetCurrentCommandID 再读 RobotMode，消除先读到上一条指令 RobotMode=5 的竞态窗口
            cur_reply = self.dashboard.GetCurrentCommandID()
            err_c, cur_body = self._parse_reply(cur_reply)
            cur_id = int(cur_body) if (err_c == 0 and cur_body) else -1

            mode_reply = self.dashboard.RobotMode()
            err_m, mode_body = self._parse_reply(mode_reply)
            if err_m != 0:
                raise RobotCommandError(f"RobotMode() 查询失败: {mode_reply}")
            mode = int(mode_body)

            if mode in (9, 11):
                err_id_reply = self.dashboard.GetErrorID()
                raise RobotCommandError(
                    f"运动期间触发报警/碰撞（RobotMode={mode}），GetErrorID={err_id_reply}"
                )

            id_ok = (cmd_id is None) or (cur_id >= cmd_id)
            pos_err: Optional[float] = None
            still_delta: Optional[float] = None
            pose_ok = True
            still_ok = True
            curr_pose: Optional[List[float]] = None

            if mode == 5 and id_ok and (target_pose is not None or still_tol_mm is not None):
                curr_pose = self.get_pose()
                if target_pose is not None:
                    pos_err = math.sqrt(
                        (curr_pose[0] - target_pose[0]) ** 2
                        + (curr_pose[1] - target_pose[1]) ** 2
                        + (curr_pose[2] - target_pose[2]) ** 2
                    )
                    pose_ok = pos_err <= pos_tol_mm
                if still_tol_mm is not None and prev_pose is not None:
                    still_delta = math.sqrt(
                        (curr_pose[0] - prev_pose[0]) ** 2
                        + (curr_pose[1] - prev_pose[1]) ** 2
                        + (curr_pose[2] - prev_pose[2]) ** 2
                    )
                    still_ok = still_delta <= still_tol_mm

            if mode == 5 and id_ok and pose_ok and still_ok:
                stable_hits += 1
                if curr_pose is not None:
                    prev_pose = curr_pose
                if stable_hits >= required_hits:
                    return
                time.sleep(0.05)
                continue

            stable_hits = 0
            prev_pose = curr_pose if (mode == 5 and id_ok and pose_ok) else None

            if time.time() - t0 > self.timeout_sec:
                err_note = f", pos_err={pos_err:.2f}mm" if pos_err is not None else ""
                still_note = f", still_delta={still_delta:.2f}mm" if still_delta is not None else ""
                raise TimeoutError(
                    f"等待运动到位超时（>{self.timeout_sec}s），label={label}, mode={mode}, cur_id={cur_id}, target_id={cmd_id}{err_note}{still_note}"
                )
            time.sleep(0.05)

    def wait_stationary(
        self,
        target_pose: Optional[List[float]],
        label: str,
        pos_tol_mm: Optional[float] = None,
        still_tol_mm: Optional[float] = None,
        required_hits: Optional[int] = None,
    ) -> None:
        """显式同步静止屏障：用于 P8 放料前后二次确认机械臂物理完全静止（RobotMode==5 且位移变化趋零）。"""
        p_tol = float(self.safety_cfg.get("p8_sync_pos_tol_mm", 0.5)) if pos_tol_mm is None else float(pos_tol_mm)
        s_tol = float(self.safety_cfg.get("p8_sync_still_tol_mm", 0.15)) if still_tol_mm is None else float(still_tol_mm)
        hits = int(self.safety_cfg.get("p8_sync_stable_hits", 3)) if required_hits is None else int(required_hits)
        self.sync(
            None,
            label=label,
            target_pose=target_pose,
            pos_tol_mm=p_tol,
            still_tol_mm=s_tol,
            required_hits=hits,
        )

    def mov_j(self, pose: List[float], label: str) -> None:
        check_soft_limits(pose, self.soft_limits, label=label)
        if self.dry_run:
            self._log_plan(
                f"MovJ({fmt_pose(pose)}, coordinateMode=0, user={self.user}, tool={self.tool}, cp=0)  # {label} [软限位通过]"
            )
            self.sync(None, label=label, target_pose=pose)
            return

        reply = self.dashboard.MovJ(
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
            0, user=self.user, tool=self.tool, cp=0,
        )
        err, body = self._parse_reply(reply)
        if err != 0:
            raise RobotCommandError(f"MovJ [{label}] 下发失败: {reply}")
        cmd_id = int(body) if body else None
        print(f"  [MovJ] {label} -> {fmt_pose(pose)} (cmd_id={cmd_id})")
        self.sync(cmd_id, label=label, target_pose=pose)

    def mov_l(
        self,
        pose: List[float],
        label: str,
        v: Optional[int] = None,
        strict_sync: bool = False,
    ) -> None:
        check_soft_limits(pose, self.soft_limits, label=label)
        v_arg = -1 if v is None else int(v)
        v_note = f", v={v_arg}" if v is not None else ""
        pos_tol = float(self.safety_cfg.get("p8_sync_pos_tol_mm", 0.5)) if strict_sync else 1.5
        still_tol = float(self.safety_cfg.get("p8_sync_still_tol_mm", 0.15)) if strict_sync else None
        hits = int(self.safety_cfg.get("p8_sync_stable_hits", 3)) if strict_sync else 2

        if self.dry_run:
            self._log_plan(
                f"MovL({fmt_pose(pose)}, coordinateMode=0, user={self.user}, tool={self.tool}{v_note}, cp=0)  # {label} [软限位通过]"
            )
            self.sync(
                None, label=label, target_pose=pose,
                pos_tol_mm=pos_tol, still_tol_mm=still_tol, required_hits=hits,
            )
            return

        reply = self.dashboard.MovL(
            pose[0], pose[1], pose[2], pose[3], pose[4], pose[5],
            0, user=self.user, tool=self.tool, v=v_arg, cp=0,
        )
        err, body = self._parse_reply(reply)
        if err != 0:
            raise RobotCommandError(f"MovL [{label}] 下发失败: {reply}")
        cmd_id = int(body) if body else None
        print(f"  [MovL] {label} -> {fmt_pose(pose)}{v_note} (cmd_id={cmd_id})")
        self.sync(
            cmd_id, label=label, target_pose=pose,
            pos_tol_mm=pos_tol, still_tol_mm=still_tol, required_hits=hits,
        )

    def do_instant(self, index: int, status: int, label: str) -> None:
        if self.dry_run:
            self._log_plan(f"DOInstant({index}, {status})  # {label}")
            return

        reply = self.dashboard.DOInstant(index, status)
        err, _ = self._parse_reply(reply)
        if err != 0:
            raise RobotCommandError(f"DOInstant({index}, {status}) [{label}] 失败: {reply}")
        print(f"  [DO] DOInstant({index}, {status})  # {label}")

    def get_di(self, index: int, label: str = "", dry_run_value: int = 1) -> int:
        if self.dry_run:
            note = f"  # {label}" if label else ""
            self._log_plan(f"DI({index}) -> {dry_run_value}{note}")
            return int(dry_run_value)

        reply = self.dashboard.DI(index)
        err, body = self._parse_reply(reply)
        if err != 0:
            raise RobotCommandError(f"DI({index}) [{label}] 查询失败: {reply}")
        val = int(body)
        if val not in (0, 1):
            raise RobotCommandError(f"DI({index}) [{label}] 返回异常值: {reply}")
        return val

    def safe_move_to_p6(self) -> None:
        p6 = list(self.cfg["poses"]["P6"])
        p8 = list(self.cfg["poses"]["P8"])
        p8_hover_z = p8[2] + float(self.safety_cfg["p8_hover_offset_z"])
        p6_lifted = [p6[0], p6[1], p8_hover_z, p6[3], p6[4], p6[5]]
        check_soft_limits(p6, self.soft_limits, label="P6 安全点")
        check_soft_limits(p6_lifted, self.soft_limits, label="前往 P6 高空过渡点")

        if self.dry_run:
            self._log_plan(
                f"GetPose(user={self.user}, tool={self.tool}) -> "
                f"若位于存料桶/P10 侧 (X < 0) 必先抬升至 Z={p8_hover_z:.4f} 再经 P6_high 高空水平退回（严禁斜降扫筒）；"
                f"否则若 Z < P6.Z({p6[2]:.4f}) 先垂直抬升至 Z={p6[2]:.4f}"
            )
            self.mov_j(p6, label="P6 安全过渡点")
            return

        curr = self.get_pose()
        if curr[0] < 0.0:
            if curr[2] < p8_hover_z - 0.5:
                lift_pose = [curr[0], curr[1], p8_hover_z, curr[3], curr[4], curr[5]]
                print(
                    f"  [防扫桶] 当前位于存料桶/P10 侧 (X={curr[0]:.4f}, Z={curr[2]:.4f})，"
                    f"先垂直抬升至 P8.Z+30mm ({p8_hover_z:.4f}) 再经 P6_high 高空退回"
                )
                self.mov_l(lift_pose, label="存料桶/P10 侧垂直抬升至 P8.Z+30mm")
            self.mov_j(p6_lifted, label="高空水平退回 P6_high")
            self.mov_l(p6, label="从 P6_high 垂直下降回 P6 安全过渡点")
            return
        if curr[2] < p6[2]:
            lift_pose = [curr[0], curr[1], p6[2], curr[3], curr[4], curr[5]]
            print(f"  当前 Z={curr[2]:.4f} 低于 P6.Z={p6[2]:.4f}，先垂直抬升至安全高度")
            self.mov_l(lift_pose, label="前往 P6 前垂直抬升")
        self.mov_j(p6, label="P6 安全过渡点")

    def safe_move_to_p9(self) -> None:
        p6 = list(self.cfg["poses"]["P6"])
        p8 = list(self.cfg["poses"]["P8"])
        p9 = list(self.cfg["poses"]["P9"])
        p8_hover_z = p8[2] + float(self.safety_cfg["p8_hover_offset_z"])
        p6_lifted = [p6[0], p6[1], p8_hover_z, p6[3], p6[4], p6[5]]
        check_soft_limits(p6_lifted, self.soft_limits, label="前往 P9 防扫桶 P6 高空退避点")

        if self.dry_run:
            self._log_plan(
                f"GetPose(user={self.user}, tool={self.tool}) -> "
                f"若当前 X < 0（存料桶/P10 侧），必先抬升至 Z={p8_hover_z:.4f} 并水平 MovJ 退回 P6_high {fmt_pose(p6_lifted)} [软限位通过] 再前往 P9；"
                f"否则若当前 Z < P9.Z({p9[2]:.4f})，先垂直 MovL 抬升至 Z={p9[2]:.4f}"
            )
            self.mov_j(p9, label="P9 拍照点")
            return

        curr = self.get_pose()
        if curr[0] < 0.0:
            if curr[2] < p8_hover_z - 0.5:
                lift_pose = [curr[0], curr[1], p8_hover_z, curr[3], curr[4], curr[5]]
                print(
                    f"  [防扫桶] 当前位于存料桶/P10 侧 (X={curr[0]:.4f} < 0, Z={curr[2]:.4f} < {p8_hover_z:.4f})，"
                    f"先垂直抬升至 P8.Z+30mm 并经 P6_high 高空退回"
                )
                self.mov_l(lift_pose, label="前往 P9 前存料桶/P10 侧垂直抬升至 P8.Z+30mm")
            self.mov_j(p6_lifted, label="前往 P9 前高空水平退回 P6_high")
        elif curr[2] < p9[2]:
            lift_pose = [curr[0], curr[1], p9[2], curr[3], curr[4], curr[5]]
            print(f"  当前 Z={curr[2]:.4f} 低于 P9.Z={p9[2]:.4f}，先垂直抬升至安全高度")
            self.mov_l(lift_pose, label="前往 P9 前垂直抬升")
        self.mov_j(p9, label="P9 拍照点")

    def close(self) -> None:
        if self.dashboard is not None:
            if self.buzzer_active:
                try:
                    self.set_buzzer(False, label="关闭连接前兜底静音蜂鸣器 DO 5=0")
                except Exception:
                    pass
            try:
                self.dashboard.close()
            except Exception:
                pass
            finally:
                # 置 0 防止 DobotApi.__del__ 析构时重复关闭已关闭的 socket 触发 [WinError 10038]
                self.dashboard.socket_dobot = 0
                self.dashboard = None


# -------------------- 业务路径编排 --------------------

def get_slot_pose(cfg: dict, slot_id: str) -> List[float]:
    pose = list(cfg["tray"]["slots"][slot_id])
    # 强制以 tray.pick_z 作为生效取料 Z 高度
    pose[2] = float(cfg["tray"]["pick_z"])
    return pose


def execute_hover_only(ctrl: DobotV4Controller, cfg: dict, slot_ids: List[str]) -> None:
    hover_dz = float(cfg["safety"]["tray_hover_offset_z"])
    ctrl.set_stack_light("yellow")
    for slot_id in slot_ids:
        slot_pose = get_slot_pose(cfg, slot_id)
        hover_pose = [
            slot_pose[0], slot_pose[1], slot_pose[2] + hover_dz,
            slot_pose[3], slot_pose[4], slot_pose[5],
        ]
        ctrl.mov_j(hover_pose, label=f"槽 {slot_id} 正上方 +{hover_dz:.0f}mm 悬停验证（不下降、不吸气）")
    ctrl.set_stack_light("off")


def execute_pick_and_drop(
    ctrl: DobotV4Controller,
    cfg: dict,
    slot_ids: List[str],
    suction_hold_override: Optional[float] = None,
    mock_jam_on_drop: Optional[int] = None,
    mock_jam_rechecks: int = 1,
    drop_counter: Optional[List[int]] = None,
) -> None:
    hover_dz = float(cfg["safety"]["tray_hover_offset_z"])
    p8_hover_dz = float(cfg["safety"]["p8_hover_offset_z"])
    suction_hold_sec = (
        float(suction_hold_override)
        if suction_hold_override is not None
        else float(cfg["safety"]["suction_hold_sec"])
    )
    drop_settle_sec = float(cfg["safety"].get("drop_settle_sec", 0.30))
    post_drop_dwell_sec = float(cfg["safety"].get("post_drop_dwell_sec", 0.60))
    blow_pulse_sec = float(cfg["safety"]["blow_pulse_sec"])
    place_speed = cfg["robot"].get("place_speed_factor")

    vacuum_do = int(cfg["io"]["vacuum_do"])
    blow_do = int(cfg["io"]["blow_do"])

    p6 = list(cfg["poses"]["P6"])
    p8 = list(cfg["poses"]["P8"])
    p8_hover_z = p8[2] + p8_hover_dz
    p6_lifted = [p6[0], p6[1], p8_hover_z, p6[3], p6[4], p6[5]]
    p8_hover = [p8[0], p8[1], p8_hover_z, p8[3], p8[4], p8[5]]

    p8_chk_cfg = cfg.get("p8_check", {})
    enable_p10_check = bool(p8_chk_cfg.get("enabled", True))
    p10_pose_name = str(p8_chk_cfg.get("pose_name", "P10"))
    p10_settle_sec = float(p8_chk_cfg.get("settle_sec", 0.5))
    jam_buzzer_sec = float(p8_chk_cfg.get("jam_buzzer_sec", 2.0))
    jam_recheck_interval = float(p8_chk_cfg.get("jam_recheck_interval_sec", 5.0))
    jam_max_rechecks = int(p8_chk_cfg.get("jam_max_recheck_rounds", 0))
    p10_pose = list(cfg["poses"][p10_pose_name]) if enable_p10_check else None

    if drop_counter is None:
        drop_counter = [0]

    for slot_id in slot_ids:
        t_slot_start = time.perf_counter()
        ctrl.set_stack_light("green")
        slot_pose = get_slot_pose(cfg, slot_id)
        slot_hover = [
            slot_pose[0], slot_pose[1], slot_pose[2] + hover_dz,
            slot_pose[3], slot_pose[4], slot_pose[5],
        ]

        # 1. 托盘取料：+50mm 悬停 -> 垂直下降 -> 吸稳 -> 垂直抬回 +50mm
        ctrl.mov_j(slot_hover, label=f"槽 {slot_id} 上方 +{hover_dz:.0f}mm 悬停")
        ctrl.mov_l(slot_pose, label=f"槽 {slot_id} 垂直下降取料 (Z={slot_pose[2]:.4f})")
        ctrl.switch_to_suction(label=f"槽 {slot_id} 开启真空吸气")
        if ctrl.dry_run:
            ctrl._log_plan(f"sleep({suction_hold_sec}s)  # 等待吸稳，随后 holding_part = True")
        else:
            time.sleep(suction_hold_sec)
        ctrl.holding_part = True
        ctrl.mov_l(slot_hover, label=f"槽 {slot_id} 吸起垂直抬升回 +{hover_dz:.0f}mm")

        # 2. 经 P6 安全过渡并抬升至 P8.Z + 30mm -> 移至 P8_safe -> 低速垂直下放至 P8 并严格零位移静止同步
        ctrl.mov_j(p6, label="P6 安全过渡点")
        ctrl.mov_l(p6_lifted, label=f"P6 垂直抬升至 P6_high (Z={p8_hover_z:.4f})")
        ctrl.mov_j(p8_hover, label=f"水平移至 P8_safe 存料桶正上方 +{p8_hover_dz:.0f}mm")
        t_p8_start = time.perf_counter()
        ctrl.mov_l(p8, label="慢速垂直下降至 P8 放料点（严格静止同步）", v=place_speed, strict_sync=True)

        # 3. P8 强制同步静止放料时序：Sync 稳停 -> 消抖 -> 切换吸气为放气(DO 10=0 -> DO 9=1 持续放气 -> DO 9=0) -> 二次 Sync 确认静止 -> 放料后停顿脱离
        if drop_settle_sec > 0.0:
            if ctrl.dry_run:
                ctrl._log_plan(f"sleep({drop_settle_sec:.2f}s)  # P8 到位消抖（确保完全无残振）")
            else:
                time.sleep(drop_settle_sec)

        ctrl.switch_to_release(blow_pulse_sec, label="P8 放料回料桶")

        ctrl.wait_stationary(p8, label="P8 松料后二次 Sync 静止屏障（严禁提前抬升）")
        if post_drop_dwell_sec > 0.0:
            if ctrl.dry_run:
                ctrl._log_plan(f"sleep({post_drop_dwell_sec:.2f}s)  # P8 放料后静止等待圆块彻底脱离并落入筒内")
            else:
                time.sleep(post_drop_dwell_sec)

        # 4. 确认静止脱离后，先慢速垂直抬升回 P8_safe (P8.Z + 30mm)，避免低空扫筒
        ctrl.mov_l(
            p8_hover,
            label=f"放料脱离后慢速垂直抬升回 P8_safe (P8.Z+{p8_hover_dz:.0f}mm)",
            v=place_speed,
            strict_sync=True,
        )
        dt_p8 = time.perf_counter() - t_p8_start
        print(f"  [P8放料] 槽 {slot_id} 慢速下降+同步静止放料+抬升回 P8_safe 耗时: {dt_p8:.2f}s", flush=True)

        # 5. 前往 P10 (P_check) 进行料筒口颜色无关几何卡料视觉检测
        #    若堵塞：红灯常亮 + 蜂鸣器仅响 2.0s 后自动关闭 + 原地停在 P10；
        #    每 5.0s 自动再次拍照复检，一旦通畅即恢复正常灯态、经高空退回 P6 并继续后续任务
        drop_counter[0] += 1
        if enable_p10_check and p10_pose is not None:
            t_p10_start = time.perf_counter()
            p10_rechecks = 0
            ctrl.set_stack_light("yellow")
            ctrl.mov_j(p10_pose, label=f"经 P8_safe 防扫筒移至 {p10_pose_name} (P_check) 卡料检测拍照点")
            if ctrl.dry_run:
                ctrl._log_plan(f"sleep({p10_settle_sec:.2f}s)  # {p10_pose_name} 停稳消抖后拍照")
                sim_jammed = (mock_jam_on_drop is not None and drop_counter[0] == mock_jam_on_drop)
                if sim_jammed:
                    reason = f"[dry-run 模拟] 第 {drop_counter[0]} 颗（槽 {slot_id}）在 {p10_pose_name} 检出料筒口堵塞"
                    ctrl.trigger_jam_alarm(reason=reason, buzzer_sec=jam_buzzer_sec)
                    recheck_round = 0
                    while True:
                        recheck_round += 1
                        p10_rechecks = recheck_round
                        if jam_max_rechecks > 0 and recheck_round > jam_max_rechecks:
                            raise TubeJamError(reason, slot_id=slot_id, reason=reason)
                        ctrl._log_plan(
                            f"sleep({jam_recheck_interval:.2f}s)  # 保持红灯常亮(蜂鸣器已关)、机械臂停驻 {p10_pose_name}，等待后第 {recheck_round} 次复拍"
                        )
                        if mock_jam_rechecks > 0 and recheck_round >= mock_jam_rechecks:
                            ctrl.jam_halted = False
                            ctrl._log_plan(
                                f"[VLM 模拟第 {recheck_round} 次复拍通畅] {p10_pose_name} 料口堵塞已解除 -> 恢复正常灯态并继续下一项拾取任务"
                            )
                            break
                        ctrl._log_plan(
                            f"[VLM 模拟第 {recheck_round} 次复拍仍堵塞] 保持红灯常亮且不再重复鸣响蜂鸣器，继续等待 {jam_recheck_interval:.1f}s 复拍"
                        )
                        if mock_jam_rechecks <= 0 and jam_max_rechecks == 0:
                            raise TubeJamError(reason, slot_id=slot_id, reason=reason)
                else:
                    ctrl._log_plan(
                        f"[VLM 模拟判定正常] {p10_pose_name} 料筒口无卡料（若堵塞则红灯常亮+蜂鸣器响 {jam_buzzer_sec:.1f}s，每 {jam_recheck_interval:.1f}s 复拍自恢复）"
                    )
            else:
                print(f"  [{p10_pose_name}] 已停稳，等待 {p10_settle_sec:.2f}s 消抖后拍照检测卡料 ...", flush=True)
                time.sleep(p10_settle_sec)
                t_cam = time.perf_counter()
                raw_p10 = capture_d405_headless(cfg["camera"], IMAGES_DIR, tag=f"p10_check_s{slot_id}")
                dt_cam = time.perf_counter() - t_cam
                print(f"  [D405] 已保存 {p10_pose_name} 卡料检测图: {raw_p10} (拍照耗时 {dt_cam:.2f}s)", flush=True)
                is_jammed, reason, roi_path, elapsed = detect_p8_tube_jam(raw_p10, cfg)
                print(
                    f"  [P10拍照+VLM推理] 槽 {slot_id} 初判={'【卡料 JAMMED】' if is_jammed else '【正常 NORMAL】'} "
                    f"| 拍照 {dt_cam:.2f}s + VLM {elapsed:.2f}s | 依据: {reason} | 调试图: {roi_path}",
                    flush=True,
                )
                if is_jammed:
                    ctrl.trigger_jam_alarm(reason=reason, buzzer_sec=jam_buzzer_sec)
                    print(
                        f"  [{p10_pose_name} 堵塞等待恢复] 蜂鸣器已响 {jam_buzzer_sec:.1f}s 并自动关闭，警示灯红灯常亮，机械臂停在 {p10_pose_name}。\n"
                        f"  请清理料筒口卡料，程序将在 {jam_recheck_interval:.1f}s 后自动再次拍照检测；通畅后自动恢复运行...",
                        flush=True,
                    )
                    recheck_round = 0
                    while True:
                        recheck_round += 1
                        p10_rechecks = recheck_round
                        if jam_max_rechecks > 0 and recheck_round > jam_max_rechecks:
                            raise TubeJamError(
                                f"槽 {slot_id} 放料后在 {p10_pose_name} 连续 {jam_max_rechecks} 次复拍仍堵塞：{reason}",
                                slot_id=slot_id,
                                reason=reason,
                                raw_img=raw_p10,
                                roi_img=roi_path,
                                elapsed_sec=elapsed,
                            )
                        print(
                            f"  [{p10_pose_name}] 等待 {jam_recheck_interval:.1f}s 后进行第 {recheck_round} 次复拍（红灯常亮、机械臂静止）...",
                            flush=True,
                        )
                        time.sleep(jam_recheck_interval)
                        t_rcam = time.perf_counter()
                        raw_p10 = capture_d405_headless(
                            cfg["camera"], IMAGES_DIR, tag=f"p10_recheck_s{slot_id}_r{recheck_round}"
                        )
                        dt_rcam = time.perf_counter() - t_rcam
                        print(f"  [D405] 已保存 {p10_pose_name} 第 {recheck_round} 次复拍图: {raw_p10} (拍照耗时 {dt_rcam:.2f}s)", flush=True)
                        is_jammed, reason, roi_path, elapsed = detect_p8_tube_jam(raw_p10, cfg)
                        print(
                            f"  [P10拍照+VLM推理 复拍#{recheck_round}] 槽 {slot_id} 判定="
                            f"{'【仍卡料 JAMMED】' if is_jammed else '【已通畅 NORMAL】'} "
                            f"| 拍照 {dt_rcam:.2f}s + VLM {elapsed:.2f}s | 依据: {reason} | 调试图: {roi_path}",
                            flush=True,
                        )
                        if not is_jammed:
                            ctrl.jam_halted = False
                            print(
                                f"  [{p10_pose_name} 自动恢复] 第 {recheck_round} 次复拍确认料筒口无堵塞！"
                                "警示灯恢复正常状态，继续后续拾取任务。",
                                flush=True,
                            )
                            break
                        # 仍堵塞：保持红灯常亮（蜂鸣器不再重响），5 秒后继续复拍
                        ctrl.set_stack_light("red")

            dt_p10 = time.perf_counter() - t_p10_start
            print(
                f"  [P10拍照+VLM推理] 槽 {slot_id} P10 阶段总耗时: {dt_p10:.2f}s（含自恢复复拍次数={p10_rechecks}）",
                flush=True,
            )
            # 判定正常（含堵塞清理复拍通畅后）：强制经高空过渡点（P8_safe -> P6_high）再垂直落回 P6，严禁从 P10 斜降回 P6
            ctrl.set_stack_light("green")
            ctrl.mov_j(p8_hover, label=f"{p10_pose_name} 正常：先回 P8_safe 高空净空点 (Z={p8_hover_z:.4f})")

        # 6. 高空水平平移至 P6_high -> 垂直下降回 P6
        ctrl.mov_j(p6_lifted, label=f"高空水平平移回 P6_high (Z={p8_hover_z:.4f})")
        ctrl.mov_l(p6, label="垂直下降返回 P6 安全过渡点")
        dt_slot = time.perf_counter() - t_slot_start
        print(f"  [单颗分拣完成] 槽 {slot_id} 取料+P8放料+P10检测+回P6 总耗时: {dt_slot:.2f}s", flush=True)


def print_slot_table(
    slots: Dict[str, str],
    target_color: str,
    title: str,
    watch_slots: Optional[List[str]] = None,
) -> None:
    print(title)
    for sid in [str(i) for i in range(1, 7)]:
        val = slots[sid]
        if watch_slots is not None and sid in watch_slots:
            if val == "空":
                marker = "  <-- 已清空"
            elif val == target_color:
                marker = "  <-- 未清空(仍为目标色)"
            else:
                marker = "  <-- 异常残留"
        elif watch_slots is None and val == target_color:
            marker = "  <-- 命中目标"
        else:
            marker = ""
        print(f"  槽 {sid}: {val}{marker}")


def handle_jam_alarm_and_wait_reset(
    ctrl: DobotV4Controller,
    cfg: dict,
    exc: TubeJamError,
) -> None:
    """P10 检出卡料后的统一停机告警与人工安全复位入口（严禁自动继续放料）。"""
    buzzer_do = int(cfg.get("io", {}).get("buzzer_do", 5))
    red_do = int(cfg.get("io", {}).get("light_red_do", 8))
    if ctrl.buzzer_active:
        try:
            ctrl.set_buzzer(False, label=f"停机兜底确保蜂鸣器静音 DO {buzzer_do}=0")
        except Exception:
            pass
    print("\n" + "!" * 68)
    print("【紧急告警：P10 料筒口检测到圆块卡料 — 机械臂已原地停驻在 P10！】")
    print(f"  触发槽位   : {exc.slot_id or '未知'}")
    print(f"  判定依据   : {exc.reason or str(exc)}")
    if exc.raw_img is not None:
        print(f"  P10 原图   : {exc.raw_img}")
    if exc.roi_img is not None:
        print(f"  P10 检测图 : {exc.roi_img}")
    print(f"  报警输出   : 蜂鸣器 DO {buzzer_do} = 0 (已自动静音) + 警示灯红灯 DO {red_do} = 1 (常亮)")
    print("  安全状态   : 已中断后续所有抓取与放料动作，机械臂保持在 P10 不动。")
    print("!" * 68)

    if ctrl.dry_run:
        ctrl._log_plan(
            f"[dry-run 卡料复位演练] 蜂鸣器已自动关闭(DO {buzzer_do}=0)，等待人工清理卡料后可灭红灯并高空退回 P6"
        )
        return

    try:
        ans = input(
            f"\n蜂鸣器已自动静音 (DO {buzzer_do}=0)，请人工清理料筒口卡料后操作：\n"
            f"  - 直接按回车：灭红灯，机械臂保持停在 P10；\n"
            f"  - 输入 reset 后按回车：灭红灯 + 经高空(P8_safe->P6_high)安全退回 P6。\n"
            "请选择 [回车灭灯原地保持 / reset 高空退回 P6]: "
        ).strip().lower()
        ctrl.silence_and_reset_alarm(move_to_p6=(ans == "reset"))
        print("[安全复位] 警示灯已复位完成。")
    except (EOFError, KeyboardInterrupt):
        try:
            ctrl.set_buzzer(False, label=f"中断安全静音 DO {buzzer_do}=0")
        except Exception:
            pass
        print("\n[安全复位] 已确认蜂鸣器静音，机械臂保持原地不动。")


def run_post_verify_closed_loop(
    ctrl: DobotV4Controller,
    cfg: dict,
    target_color: str,
    target_slots: List[str],
    initial_slots: Dict[str, str],
    mock_verify_queue: Optional[List[Dict[str, str]]] = None,
    mock_jam_on_drop: Optional[int] = None,
    mock_jam_rechecks: int = 1,
    drop_counter: Optional[List[int]] = None,
) -> Tuple[bool, Dict[str, str]]:
    """Phase 2 视觉闭环：返回 P9 复拍确认目标槽位已清空；若漏吸则仅对漏吸槽安全重试最多 1 次，仍未清空立即熔断回 P6。"""
    cl_cfg = cfg.get("closed_loop", {})
    max_retries = int(cl_cfg.get("max_retries_per_slot", 1))
    retry_suction_hold = cl_cfg.get("retry_suction_hold_sec")
    settle_sec = float(cfg["safety"]["photo_settle_sec"])
    p6 = list(cfg["poses"]["P6"])
    latest_slots = dict(initial_slots)

    for verify_round in range(1, max_retries + 2):
        t_verify_start = time.perf_counter()
        print(f"\n[P9复检 第 {verify_round}/{max_retries + 1} 轮] 前往 P9 拍照核对槽位 {target_slots} ...", flush=True)
        ctrl.set_stack_light("yellow")
        ctrl.safe_move_to_p9()

        elapsed = 0.0
        if ctrl.dry_run:
            ctrl._log_plan(f"sleep({settle_sec}s)  # P9 复检拍照前消抖")
            if mock_verify_queue and (verify_round - 1) < len(mock_verify_queue):
                verify_slots = dict(mock_verify_queue[verify_round - 1])
                print(f"[dry-run] 使用模拟第 {verify_round} 轮复检槽位结果: {verify_slots}", flush=True)
            else:
                verify_slots = {
                    sid: ("空" if sid in target_slots else initial_slots[sid])
                    for sid in [str(i) for i in range(1, 7)]
                }
                print(f"[dry-run] 默认模拟第 {verify_round} 轮复检通过（目标槽位 {target_slots} 均已清空）", flush=True)
        else:
            print(f"已到达 P9，等待 {settle_sec}s 消抖后复检拍照 ...", flush=True)
            time.sleep(settle_sec)
            t_vcam = time.perf_counter()
            raw_img_path = capture_d405_headless(cfg["camera"], IMAGES_DIR, tag=f"verify{verify_round}")
            dt_vcam = time.perf_counter() - t_vcam
            print(f"[D405] 已保存复检彩图: {raw_img_path} (拍照耗时 {dt_vcam:.2f}s)", flush=True)
            verify_slots, som_path, elapsed = recognize_tray_slots(raw_img_path, cfg)
            dt_verify = time.perf_counter() - t_verify_start
            print(
                f"[P9复检] 第 {verify_round} 轮（槽 {target_slots}）总耗时: {dt_verify:.2f}s "
                f"(拍照 {dt_vcam:.2f}s + VLM {elapsed:.2f}s) | 调试图: {som_path}",
                flush=True,
            )

        latest_slots = dict(verify_slots)
        print_slot_table(
            verify_slots, target_color,
            f"第 {verify_round} 轮复检 1~6 号圆槽状态：",
            watch_slots=target_slots,
        )

        missed_slots = [sid for sid in target_slots if verify_slots[sid] == target_color]
        unexpected_slots = {
            sid: verify_slots[sid]
            for sid in target_slots
            if verify_slots[sid] not in ("空", target_color)
        }

        if not missed_slots and not unexpected_slots:
            print(f"\n[Phase 2 闭环通过] 原目标槽位 {target_slots} 已全部核对为【空】，返回安全点 P6。")
            ctrl.mov_j(p6, label="复检通过，返回 P6 安全点")
            return True, latest_slots

        if unexpected_slots:
            ctrl.set_stack_light("red")
            print(
                f"\n[熔断告警] 复检发现原目标槽位出现非空/非目标色异常残留: {unexpected_slots}！"
                "严禁自动 ClearError 后盲目重试，立即停回安全点 P6 并熔断停机！"
            )
            ctrl.mov_j(p6, label="复检异常熔断，退回 P6 安全点")
            return False, latest_slots

        if verify_round <= max_retries:
            hold_desc = (
                f"{float(retry_suction_hold):.2f}s"
                if retry_suction_hold is not None
                else f"{float(cfg['safety']['suction_hold_sec']):.2f}s"
            )
            print(
                f"\n[漏吸告警] 第 {verify_round} 轮复检发现槽位 {missed_slots} 仍有【{target_color}】物料，"
                f"仅对漏吸槽位安全重试（最多 {max_retries} 次，吸稳={hold_desc}）..."
            )
            execute_pick_and_drop(
                ctrl, cfg, missed_slots,
                suction_hold_override=retry_suction_hold,
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
                drop_counter=drop_counter,
            )
        else:
            ctrl.set_stack_light("red")
            print(
                f"\n[熔断告警] 连续 {verify_round} 次复检后槽位 {missed_slots} 仍未清空（仍有【{target_color}】物料）！"
                f"已达单槽最大重试上限（{max_retries} 次），严禁自动 ClearError 后盲目重试，立即停回安全点 P6 并熔断停机！"
            )
            ctrl.mov_j(p6, label="连续两次未清空熔断，退回 P6 安全点")
            return False, latest_slots

    return False, latest_slots


def scan_tray_at_p9(
    ctrl: DobotV4Controller,
    cfg: dict,
    photo_tag: str = "",
) -> Dict[str, str]:
    """移动至 P9 并完成 D405 拍照与 Qwen3-VL 槽位颜色识别（dry-run 使用最新本地图片）。"""
    ctrl.set_stack_light("yellow")
    ctrl.safe_move_to_p9()
    settle_sec = float(cfg["safety"]["photo_settle_sec"])
    if ctrl.dry_run:
        ctrl._log_plan(f"sleep({settle_sec}s)  # P9 拍照前消抖")
        raw_img_path = get_latest_raw_image(IMAGES_DIR)
    else:
        print(f"已到达 P9，等待 {settle_sec}s 消抖后自动拍照 ...")
        time.sleep(settle_sec)
        raw_img_path = capture_d405_headless(cfg["camera"], IMAGES_DIR, tag=photo_tag)
        print(f"[D405] 已无头保存最新彩图: {raw_img_path}")

    print(f"\n[VLM] 使用图片进行 Set-of-Mark 识别: {raw_img_path}")
    slots, som_path, elapsed = recognize_tray_slots(raw_img_path, cfg)
    print(f"[VLM] 已保存标注调试图: {som_path}")
    print(f"[VLM] 推理耗时: {elapsed:.2f} 秒")
    return slots


def run_color_sort_cycle(
    ctrl: DobotV4Controller,
    cfg: dict,
    target_color: str,
    initial_slots_override: Optional[Dict[str, str]] = None,
    mock_verify_queue: Optional[List[Dict[str, str]]] = None,
    photo_tag: str = "",
    mock_jam_on_drop: Optional[int] = None,
    mock_jam_rechecks: int = 1,
    drop_counter: Optional[List[int]] = None,
    target_slots_override: Optional[List[str]] = None,
) -> Tuple[bool, Dict[str, str], List[str]]:
    """执行单色（或指定精确槽号顺序）完整视觉分拣、P10 卡料检测与 Phase 2 复检闭环。返回 (是否闭环通过, 更新后槽位状态, 命中槽位列表)。"""
    if initial_slots_override is not None:
        slots = dict(initial_slots_override)
    else:
        slots = scan_tray_at_p9(ctrl, cfg, photo_tag=photo_tag)

    print_slot_table(slots, target_color, "\n1~6 号圆槽识别结果：")
    if target_slots_override is not None:
        matched_slots = [sid for sid in target_slots_override if slots.get(sid, "空") != "空"]
    else:
        matched_slots = [str(i) for i in range(1, 7) if slots[str(i)] == target_color]
    if not matched_slots:
        print(f"\n托盘中未找到目标颜色【{target_color}】的物料，跳过本轮。")
        return True, slots, []

    print(f"\n命中槽位编号: {matched_slots}")
    for sid in matched_slots:
        print(
            f"  槽 {sid} 抓取坐标 (User {cfg['robot']['user']}/Tool {cfg['robot']['tool']}): "
            f"{fmt_pose(get_slot_pose(cfg, sid))}"
        )

    execute_pick_and_drop(
        ctrl, cfg, matched_slots,
        mock_jam_on_drop=mock_jam_on_drop,
        mock_jam_rechecks=mock_jam_rechecks,
        drop_counter=drop_counter,
    )
    enable_post_verify = bool(cfg.get("closed_loop", {}).get("enable_post_verify", True))
    closed_ok = True
    updated_slots = {
        sid: ("空" if sid in matched_slots else slots[sid])
        for sid in [str(i) for i in range(1, 7)]
    }
    if enable_post_verify:
        closed_ok, verified_slots = run_post_verify_closed_loop(
            ctrl, cfg, target_color, matched_slots, slots,
            mock_verify_queue=mock_verify_queue,
            mock_jam_on_drop=mock_jam_on_drop,
            mock_jam_rechecks=mock_jam_rechecks,
            drop_counter=drop_counter,
        )
        updated_slots = verified_slots

    return closed_ok, updated_slots, matched_slots


def run_interactive_sort_loop(
    ctrl: DobotV4Controller,
    cfg: dict,
    initial_slots: Optional[Dict[str, str]] = None,
    mock_slots: Optional[Dict[str, str]] = None,
    mock_inputs: Optional[List[str]] = None,
    mock_jam_on_drop: Optional[int] = None,
    mock_jam_rechecks: int = 1,
) -> bool:
    """
    P9 拍照后的多轮交互式选色/排序分拣闭环：
    1. 打印 1~6 号圆槽当前颜色分布与统计；
    2. 暂停询问用户本轮回收的单色、多色顺序、自然语言指令或“全部”；
    3. 按序执行抓取、P8 同步放料、P10 视觉卡料检测与 P9 复检；
    4. 若托盘仍有余料，继续基于最新复检分布询问下一轮，直至清空或用户退出。
    """
    if initial_slots is not None:
        current_slots = dict(initial_slots)
    elif ctrl.dry_run and mock_slots is not None:
        ctrl.set_stack_light("yellow")
        ctrl.safe_move_to_p9()
        ctrl._log_plan(f"sleep({float(cfg['safety']['photo_settle_sec'])}s)  # P9 拍照前消抖")
        current_slots = dict(mock_slots)
        print(f"\n[dry-run] 使用模拟 P9 槽位分布: {current_slots}")
    else:
        current_slots = scan_tray_at_p9(ctrl, cfg, photo_tag="interactive_init")

    input_queue = list(mock_inputs) if mock_inputs is not None else None
    drop_counter = [0]
    round_idx = 0

    while True:
        round_idx += 1
        avail_colors, summary_text = summarize_tray_slots(current_slots)
        print("\n" + "-" * 64)
        print_slot_table(current_slots, "", f"【第 {round_idx} 轮交互选色】当前 1~6 号圆槽颜色分布：")
        print(f"  {summary_text}")
        print("-" * 64)

        if not avail_colors:
            print("\n[交互分拣完成] 托盘 1~6 号槽已全部清空，安全返回 P6。")
            ctrl.safe_move_to_p6()
            return True

        prompt_str = (
            f"\n当前可选颜色 {avail_colors}，请输入本轮要回收的颜色、槽号或混合顺序\n"
            "（支持精确槽号如“6蓝3蓝5白4白绿红”/“6,3,5,4”、颜色顺序如“先拿蓝色再拿红色”、“全部”清空 / 输入 q 退出）: "
        )
        if input_queue is not None:
            if not input_queue:
                user_text = "q"
                print(f"{prompt_str}[dry-run 模拟输入队列已耗尽 -> 自动退出 q]")
            else:
                user_text = input_queue.pop(0)
                print(f"{prompt_str}[dry-run 模拟输入] {user_text}")
        else:
            try:
                user_text = input(prompt_str).strip()
            except EOFError:
                print("\n[交互分拣] 检测到标准输入结束，安全返回 P6 退出。")
                ctrl.safe_move_to_p6()
                return True

        pick_plan, is_exit, plan_warnings = parse_pick_plan(user_text, current_slots)
        if is_exit:
            print("\n[交互分拣] 收到退出指令，机械臂安全返回 P6。")
            ctrl.safe_move_to_p6()
            return True

        for w in plan_warnings:
            print(f"  [提示] {w}")

        if not pick_plan:
            print(f"  [提示] 未能从“{user_text}”中识别出有效槽号或颜色（当前托盘有：{avail_colors}），请重新输入。")
            continue

        plan_desc = " -> ".join(f"槽{sid}({col})" for sid, col in pick_plan)
        grouped_plan = group_pick_plan_by_color(pick_plan)
        print(f"\n[交互分拣] 本轮确认精确回收顺序: {plan_desc}")
        for step_i, (color, slot_batch) in enumerate(grouped_plan, 1):
            print(
                f"\n>>> [交互第 {round_idx} 轮 · {step_i}/{len(grouped_plan)}] "
                f"开始按序回收【{color}】槽位 {slot_batch}"
            )
            closed_ok, updated_slots, _ = run_color_sort_cycle(
                ctrl, cfg, color,
                initial_slots_override=current_slots,
                photo_tag=f"interactive_r{round_idx}_{step_i}",
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
                drop_counter=drop_counter,
                target_slots_override=slot_batch,
            )
            current_slots = updated_slots
            if not closed_ok:
                return False


def ask_human_confirm(prompt_text: str) -> bool:
    ans = input(prompt_text).strip().lower()
    return ans == "y"


# -------------------- 主流程 --------------------

def main() -> int:
    parser = argparse.ArgumentParser(
        description="CR3A + D405 + Qwen3-VL-4B 视觉分拣 + P10 卡料检测报警主控脚本（越疆 V4 SDK）"
    )
    parser.add_argument(
        "--color",
        default=None,
        help="单色目标颜色或自然语言指令，例如：蓝色、红、把白色的拿回存料桶",
    )
    parser.add_argument(
        "--order",
        default=None,
        help="多色按序分拣指令，例如：蓝,红,绿 / 蓝,其余 / 先拿蓝色再拿红色",
    )
    parser.add_argument(
        "--interactive",
        action="store_true",
        help="交互模式：在 P9 拍照打印 1~6 号槽颜色分布后，逐轮询问用户回收颜色或顺序",
    )
    parser.add_argument(
        "--reset-alarm",
        action="store_true",
        help="独立安全复位模式：关闭蜂鸣器 DO 5=0 与警示灯红灯（可配合 --return-p6 经高空退回 P6）",
    )
    parser.add_argument(
        "--return-p6",
        action="store_true",
        help="配合 --reset-alarm 使用：静音复位后经高空防扫筒路径安全退回 P6",
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "hover-only", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ hover-only（仅悬停对准）/ real（完整抓取放料）",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help=f"配置文件路径（默认：{DEFAULT_CONFIG_PATH}）",
    )
    parser.add_argument(
        "--mock-slots",
        type=str,
        default=None,
        help='仅 dry-run 可用：跳过 VLM 推理，直接传入模拟槽位 JSON，如 \'{"1":"蓝","2":"空","3":"白","4":"红","5":"蓝","6":"空"}\'',
    )
    parser.add_argument(
        "--mock-verify-slots",
        action="append",
        default=None,
        help="仅 dry-run 可用：按序模拟 P9 复检槽位 JSON（可多次传入以验证重试或熔断分支）",
    )
    parser.add_argument(
        "--mock-inputs",
        type=str,
        default=None,
        help='仅 dry-run + --interactive 可用：分号分隔模拟人工输入，如 "先拿蓝色再拿红色;全部"',
    )
    parser.add_argument(
        "--mock-p10-jam",
        type=int,
        default=None,
        help="仅 dry-run 可用：模拟第 N 颗 P8 放料后在 P10 检测到卡料（红灯常亮 + 蜂鸣器响 2s + 每 5s 复拍自恢复）",
    )
    parser.add_argument(
        "--mock-p10-jam-rechecks",
        type=int,
        default=1,
        help="仅 dry-run + --mock-p10-jam 可用：模拟经过几次 5s 复拍后恢复通畅（默认 1；<=0 表示模拟持续堵塞触发熔断）",
    )
    args = parser.parse_args()

    cfg = load_config(args.config)
    pick_z = float(cfg["tray"]["pick_z"])

    if args.reset_alarm:
        ctrl = DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
        try:
            if args.mode != "dry-run":
                move_hint = "并经高空防扫筒路径退回 P6" if args.return_p6 else "（机械臂保持原地不动）"
                if not ask_human_confirm(
                    f"\n即将连接真机关闭蜂鸣器 DO {cfg['io'].get('buzzer_do', 5)}=0 与警示灯{move_hint}，输入 y 确认: "
                ):
                    print("已人工取消复位。")
                    return 0
            ctrl.connect_and_init()
            ctrl.silence_and_reset_alarm(move_to_p6=bool(args.return_p6))
            print("[安全复位] 蜂鸣器与警示灯复位完成。")
            return 0
        finally:
            ctrl.close()

    interactive_mode = bool(args.interactive) or (args.color is None and args.order is None)
    order_tokens: List[str] = []
    target_color: Optional[str] = None
    if args.order is not None:
        order_tokens, _ = parse_color_sequence(args.order, available_colors=None)
        if not order_tokens:
            raise ValueError(f"无法从 --order='{args.order}' 解析出有效颜色序列")
    elif args.color is not None:
        target_color = parse_target_color(args.color)

    max_speed = int(cfg["robot"].get("max_speed_factor", HARD_MAX_SPEED_FACTOR))
    place_speed = cfg["robot"].get("place_speed_factor")
    drop_settle = float(cfg["safety"].get("drop_settle_sec", 0.30))
    post_drop_dwell = float(cfg["safety"].get("post_drop_dwell_sec", 0.60))
    blow_sec = float(cfg["safety"]["blow_pulse_sec"])
    cl_cfg = cfg.get("closed_loop", {})
    enable_post_verify = bool(cl_cfg.get("enable_post_verify", True))
    max_retries = int(cl_cfg.get("max_retries_per_slot", 1))
    retry_suction = cl_cfg.get("retry_suction_hold_sec")
    p8_chk = cfg.get("p8_check", {})

    mock_verify_queue: Optional[List[Dict[str, str]]] = None
    if args.mode == "dry-run" and args.mock_verify_slots:
        mock_verify_queue = [parse_vlm_slots(item) for item in args.mock_verify_slots]
    mock_inputs = (
        [s.strip() for s in args.mock_inputs.split(";") if s.strip()]
        if (args.mode == "dry-run" and args.mock_inputs is not None)
        else None
    )
    mock_jam_on_drop = args.mock_p10_jam if args.mode == "dry-run" else None
    mock_jam_rechecks = int(args.mock_p10_jam_rechecks) if args.mode == "dry-run" else 1

    print("=" * 64)
    print(f"运行模式      : {args.mode}")
    if interactive_mode:
        print("分拣方式      : 交互式多轮选色/排序（P9 拍照后逐轮询问用户）")
    elif order_tokens:
        print(f"分拣方式      : 多色按序分拣 -> {order_tokens}")
    else:
        print(f"输入指令      : {args.color} -> 解析目标颜色: 【{target_color}】")
    print(f"配置文件      : {args.config}")
    print(
        f"坐标系 / 速度 : User={cfg['robot']['user']}, Tool={cfg['robot']['tool']}, "
        f"SpeedFactor={cfg['robot']['speed_factor']}% (配置上限 {max_speed}%, P8末段place_speed={place_speed or '跟随全局'}%)"
    )
    print(f"当前生效 pick_z: {pick_z:.4f} mm（请人工核对！）")
    print(
        f"P8 同步放料   : drop_settle={drop_settle:.2f}s, 切换放气(DO {cfg['io']['blow_do']})={blow_sec:.2f}s (硬上限 {HARD_MAX_BLOW_PULSE_SEC:.2f}s), "
        f"post_drop_dwell={post_drop_dwell:.2f}s"
    )
    print(
        f"P10 卡料检测  : enabled={bool(p8_chk.get('enabled', True))}, pose={p8_chk.get('pose_name', 'P10')}, "
        f"堵塞报警=红灯常亮(DO {cfg['io']['light_red_do']})+蜂鸣器{float(p8_chk.get('jam_buzzer_sec', 2.0)):.1f}s(DO {cfg['io'].get('buzzer_do', 5)}), "
        f"每{float(p8_chk.get('jam_recheck_interval_sec', 5.0)):.1f}s自动复拍恢复"
    )
    print(
        f"Phase 2 闭环  : enable_post_verify={enable_post_verify}, "
        f"max_retries_per_slot={max_retries} (硬上限 {HARD_MAX_RETRIES_PER_SLOT}), "
        f"retry_suction_hold_sec={retry_suction if retry_suction is not None else '跟随全局'}"
    )
    print("=" * 64)

    # 1. 检查 VLM 健康状态（除非 dry-run 且使用 mock-slots）
    use_mock = args.mode == "dry-run" and args.mock_slots is not None
    if not use_mock:
        try:
            health = check_vlm_health(cfg["vlm"])
            print(f"[VLM] 健康检查通过: {health}")
        except ConnectionError as exc:
            print(f"[错误] {exc}")
            return 1

    ctrl = DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    try:
        # 交互模式 或 多色 --order 模式
        if interactive_mode or order_tokens:
            if args.mode == "hover-only":
                raise ValueError("--interactive / --order 模式仅支持 --mode dry-run 或 --mode real")
            if args.mode == "real":
                if not ask_human_confirm(
                    f"\n即将连接真机 ({cfg['robot']['ip']}:{cfg['robot']['dashboard_port']}) 并移动至 P9 拍照点，"
                    f"当前生效 pick_z={pick_z:.4f} mm。\n确认现场净空且急停在手？输入 y 继续，其他键退出: "
                ):
                    print("已人工取消执行。")
                    return 0
            ctrl.connect_and_init()
            mock_slots_dict = parse_vlm_slots(args.mock_slots) if use_mock else None

            if interactive_mode:
                closed_ok = run_interactive_sort_loop(
                    ctrl, cfg,
                    mock_slots=mock_slots_dict,
                    mock_inputs=mock_inputs,
                    mock_jam_on_drop=mock_jam_on_drop,
                    mock_jam_rechecks=mock_jam_rechecks,
                )
            else:
                if mock_slots_dict is not None:
                    ctrl.set_stack_light("yellow")
                    ctrl.safe_move_to_p9()
                    cur_slots = dict(mock_slots_dict)
                else:
                    cur_slots = scan_tray_at_p9(ctrl, cfg, photo_tag="order_init")
                avail_colors, _ = summarize_tray_slots(cur_slots)
                expanded_queue, _ = parse_color_sequence(args.order, available_colors=avail_colors)
                drop_counter = [0]
                closed_ok = True
                for idx, color in enumerate(expanded_queue, 1):
                    closed_ok, cur_slots, _ = run_color_sort_cycle(
                        ctrl, cfg, color,
                        initial_slots_override=cur_slots,
                        photo_tag=f"order_{idx}",
                        mock_jam_on_drop=mock_jam_on_drop,
                        mock_jam_rechecks=mock_jam_rechecks,
                        drop_counter=drop_counter,
                    )
                    if not closed_ok:
                        break

            if not closed_ok:
                ctrl.set_stack_light("red")
                print("\n[熔断停机] Phase 2 视觉闭环触发熔断，机械臂已停回安全点 P6。")
                return 2
            ctrl.set_stack_light("off")
            print("\n[完成] 视觉分拣 + P10 卡料检测 + Phase 2 复检闭环全部完成。")
            return 0

        # 单色 --color 模式（完全兼容原有流程）
        assert target_color is not None
        if args.mode in ("hover-only", "real"):
            if not ask_human_confirm(
                f"\n即将连接真机 ({cfg['robot']['ip']}:{cfg['robot']['dashboard_port']}) 并移动至 P9 拍照点，"
                f"当前生效 pick_z={pick_z:.4f} mm。\n确认无碰撞风险并继续？输入 y 继续，其他键退出: "
            ):
                print("已人工取消执行。")
                return 0

            ctrl.connect_and_init()
            ctrl.set_stack_light("yellow")
            ctrl.safe_move_to_p9()

            settle_sec = float(cfg["safety"]["photo_settle_sec"])
            print(f"已到达 P9，等待 {settle_sec}s 消抖后自动拍照 ...")
            time.sleep(settle_sec)
            raw_img_path = capture_d405_headless(cfg["camera"], IMAGES_DIR)
            print(f"[D405] 已无头保存最新彩图: {raw_img_path}")
        else:
            print("\n[dry-run] 模拟初始化与前往 P9 拍照点流程：")
            ctrl.connect_and_init()
            ctrl.set_stack_light("yellow")
            ctrl.safe_move_to_p9()
            raw_img_path = None if use_mock else get_latest_raw_image(IMAGES_DIR)

        # 3. 视觉识别（或 dry-run mock）
        if use_mock:
            slots = parse_vlm_slots(args.mock_slots)
            print(f"\n[dry-run] 使用模拟槽位结果: {slots}")
        else:
            print(f"\n[VLM] 使用图片进行 Set-of-Mark 识别: {raw_img_path}")
            slots, som_path, elapsed = recognize_tray_slots(raw_img_path, cfg)
            print(f"[VLM] 已保存标注调试图: {som_path}")
            print(f"[VLM] 推理耗时: {elapsed:.2f} 秒")

        print_slot_table(slots, target_color, "\n1~6 号圆槽识别结果：")

        matched_slots = [str(i) for i in range(1, 7) if slots[str(i)] == target_color]
        if not matched_slots:
            ctrl.set_stack_light("off")
            print(f"\n托盘中未找到目标颜色【{target_color}】的物料，安全退出。")
            return 0

        print(f"\n命中槽位编号: {matched_slots}")
        for sid in matched_slots:
            print(f"  槽 {sid} 抓取坐标 (User {cfg['robot']['user']}/Tool {cfg['robot']['tool']}): {fmt_pose(get_slot_pose(cfg, sid))}")

        # 4. 按模式执行路径
        drop_counter = [0]
        if args.mode == "dry-run":
            print("\n[dry-run] 计划完整抓取回 P8 存料桶 + P10 卡料检测路径（全路径软限位校验中）：")
            execute_pick_and_drop(
                ctrl, cfg, matched_slots,
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
                drop_counter=drop_counter,
            )
            if enable_post_verify:
                closed_ok, _ = run_post_verify_closed_loop(
                    ctrl, cfg, target_color, matched_slots, slots,
                    mock_verify_queue=mock_verify_queue,
                    mock_jam_on_drop=mock_jam_on_drop,
                    mock_jam_rechecks=mock_jam_rechecks,
                    drop_counter=drop_counter,
                )
                if not closed_ok:
                    print("\n[dry-run] 已完成全路径软限位校验，并触发模拟闭环熔断停机（未连接真机）。")
                    return 2
            ctrl.set_stack_light("off")
            print("\n[dry-run] 自检完成：语法、SDK 导入、VLM 识别、P10 卡料检测、Phase 2 闭环与全路径软限位校验全部通过（未连接真机）。")
            return 0

        if args.mode == "hover-only":
            if not ask_human_confirm(
                f"\n[hover-only] 即将低速移至槽位 {matched_slots} 正上方 +{cfg['safety']['tray_hover_offset_z']:.0f}mm 悬停验证对准"
                f"（不下降、不开真空）。\n输入 y 确认执行，其他键中止: "
            ):
                print("已人工取消悬停动作。")
                return 0
            execute_hover_only(ctrl, cfg, matched_slots)
            print("\n[hover-only] 悬停对准验证完成。")
            return 0

        if args.mode == "real":
            verify_hint = (
                f"每颗放料后将前往 P10 检测卡料，全部放完后返回 P9 视觉复检（漏吸最多重试 {max_retries} 次）。"
                if enable_post_verify else "每颗放料后将前往 P10 检测卡料，当前未开启 Phase 2 复检。"
            )
            if not ask_human_confirm(
                f"\n[real] 即将对槽位 {matched_slots} 执行完整抓取（pick_z={pick_z:.4f} mm）并经 P6 放回 P8 存料桶，{verify_hint}\n"
                f"输入 y 确认执行，其他键中止: "
            ):
                print("已人工取消抓取动作。")
                return 0
            execute_pick_and_drop(ctrl, cfg, matched_slots, drop_counter=drop_counter)
            if enable_post_verify:
                closed_ok, _ = run_post_verify_closed_loop(
                    ctrl, cfg, target_color, matched_slots, slots,
                    drop_counter=drop_counter,
                )
                if not closed_ok:
                    print("\n[real] Phase 2 视觉闭环触发熔断停机，机械臂已停回安全点 P6，请人工检查现场。")
                    return 2
            ctrl.set_stack_light("off")
            print("\n[real] 所有目标颜色物料已安全放回 P8 存料桶，P10 卡料检测与 Phase 2 复检全部通过并已返回 P6。")
            return 0

    except TubeJamError as exc:
        handle_jam_alarm_and_wait_reset(ctrl, cfg, exc)
        return 3
    except KeyboardInterrupt:
        try:
            ctrl.set_stack_light("red")
        except Exception:
            pass
        print("\n[中断] 检测到人工 KeyboardInterrupt！")
        if ctrl.holding_part:
            print(
                f"【防抛料保护生效】当前 holding_part=True，已保持真空 DO {cfg['io']['vacuum_do']} 开启不释放！"
                "已停止下发新运动指令，请人工安全接管机械臂！"
            )
        return 130
    except Exception as exc:
        try:
            ctrl.set_stack_light("red")
        except Exception:
            pass
        print(f"\n[异常中止] {type(exc).__name__}: {exc}")
        if ctrl.holding_part:
            print(
                f"【防抛料保护生效】当前 holding_part=True，严禁关闭真空 DO {cfg['io']['vacuum_do']}！"
                "已停止下发新运动指令，请人工安全接管机械臂！"
            )
        return 1
    finally:
        if ctrl.blow_active:
            try:
                ctrl.do_instant(int(cfg["io"]["blow_do"]), 0, label="退出兜底关闭放气阀 DO 9=0")
                ctrl.blow_active = False
            except Exception:
                pass
        if ctrl.buzzer_active:
            try:
                ctrl.set_buzzer(False, label="退出兜底关闭蜂鸣器 DO 5=0")
            except Exception:
                pass
        ctrl.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
