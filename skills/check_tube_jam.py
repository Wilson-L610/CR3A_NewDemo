# -*- coding: utf-8 -*-
"""
原子技能：check_tube_jam
在 P10 检测位（或离线样本图）执行颜色无关 CIE-Lab 梯度 + 8 扇区几何校验与本地 VLM 卡料判定。
薄封装自 pick_by_color.py，不修改原有核心检测逻辑。
"""
import argparse
import contextlib
import json
import sys
import time
from pathlib import Path
from typing import Optional

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import pick_by_color as pbc  # noqa: E402


def _emit(payload: dict, as_json: bool) -> None:
    if as_json:
        sys.stdout.write(json.dumps(payload, ensure_ascii=False) + "\n")
        sys.stdout.flush()


def _find_default_sample_image() -> Optional[Path]:
    for sub in ("normal", "jammed"):
        d = pbc.IMAGES_DIR / sub
        if d.is_dir():
            imgs = sorted(d.glob("*.jpg"))
            if imgs:
                return imgs[0].resolve()
    return None


def _run_check(args: argparse.Namespace) -> tuple[int, dict]:
    cfg = pbc.load_config(args.config)
    p8_cfg = cfg.get("p8_check", {})
    p10_name = str(p8_cfg.get("pose_name", "P10"))
    p10_pose = list(cfg["poses"][p10_name])
    p6 = list(cfg["poses"]["P6"])
    p8 = list(cfg["poses"]["P8"])
    p8_hover_z = p8[2] + float(cfg["safety"]["p8_hover_offset_z"])
    p6_lifted = [p6[0], p6[1], p8_hover_z, p6[3], p6[4], p6[5]]
    p8_hover = [p8[0], p8[1], p8_hover_z, p8[3], p8[4], p8[5]]

    ctrl = pbc.DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    t0 = time.perf_counter()

    try:
        if args.mode == "dry-run":
            ctrl.connect_and_init()
            ctrl.safe_move_to_p6()
            ctrl.mov_l(p6_lifted, label=f"抬升至 P6_high (Z={p8_hover_z:.4f})")
            ctrl.mov_j(p8_hover, label="水平移至 P8_safe")
            ctrl.mov_j(p10_pose, label=f"移至 {p10_name} 料筒口检测位")
            ctrl.mov_j(p8_hover, label="高空返回 P8_safe")
            ctrl.mov_j(p6_lifted, label="高空返回 P6_high")
            ctrl.mov_l(p6, label="垂直落回 P6")

            img_path = args.image.resolve() if args.image is not None else _find_default_sample_image()
            if img_path is None or not img_path.is_file():
                raise FileNotFoundError("dry-run 模式未找到可用离线样本图，请通过 --image 指定图片路径")

            roi_path = pbc.build_p10_check_image(img_path, pbc.DEBUG_P10_CHECK_PATH, p8_cfg)
            white_px, sectors = pbc._inspect_p10_edge_stats(roi_path, p8_cfg)
            min_px = int(p8_cfg.get("min_ring_white_px", 600))
            min_sec = int(p8_cfg.get("min_ring_sectors", 4))

            vlm_used = False
            try:
                pbc.check_vlm_health(cfg["vlm"])
                is_jammed, reason, roi_path, infer_sec = pbc.detect_p8_tube_jam(img_path, cfg)
                vlm_used = (white_px >= min_px and sectors >= min_sec)
            except ConnectionError:
                is_jammed = (white_px < min_px) or (sectors < min_sec)
                reason = (
                    f"离线几何校验完成（本地 VLM 未启动）：有效边缘={white_px}px（阈值 {min_px}），"
                    f"扇区覆盖={sectors}/8（阈值 {min_sec}）"
                )
                infer_sec = 0.0

            return 0, {
                "image": str(img_path),
                "roi_image": str(roi_path),
                "is_jammed": bool(is_jammed),
                "white_px": white_px,
                "sectors": sectors,
                "vlm_used": vlm_used,
                "reason": reason,
                "infer_sec": round(float(infer_sec), 3),
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        # real 模式：高空防扫筒前往 P10 拍照并检测
        pbc.check_vlm_health(cfg["vlm"])
        if not pbc.ask_human_confirm(
            f"\n[check_tube_jam/real] 即将连接真机经高空净空路径前往 {p10_name} 拍照检测料筒口状态，"
            "确认工作区净空且急停在手？输入 y 确认: "
        ):
            return 0, {"cancelled": True}

        ctrl.connect_and_init()
        ctrl.set_stack_light("yellow")
        ctrl.safe_move_to_p6()
        ctrl.mov_l(p6_lifted, label=f"抬升至 P6_high (Z={p8_hover_z:.4f})")
        ctrl.mov_j(p8_hover, label="水平移至 P8_safe")
        ctrl.mov_j(p10_pose, label=f"移至 {p10_name} 料筒口检测位")

        settle_sec = float(p8_cfg.get("settle_sec", 0.5))
        time.sleep(settle_sec)
        raw_p10 = pbc.capture_d405_headless(cfg["camera"], pbc.IMAGES_DIR, tag="skill_p10_check")
        is_jammed, reason, roi_path, infer_sec = pbc.detect_p8_tube_jam(raw_p10, cfg)

        if is_jammed:
            ctrl.trigger_jam_alarm(reason=reason, buzzer_sec=float(p8_cfg.get("jam_buzzer_sec", 2.0)))
            return 3, {
                "cancelled": False,
                "image": str(raw_p10),
                "roi_image": str(roi_path),
                "is_jammed": True,
                "vlm_used": True,
                "reason": reason,
                "infer_sec": round(float(infer_sec), 3),
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        ctrl.set_stack_light("green")
        ctrl.mov_j(p8_hover, label=f"{p10_name} 正常：高空返回 P8_safe")
        ctrl.mov_j(p6_lifted, label="高空水平返回 P6_high")
        ctrl.mov_l(p6, label="垂直落回 P6 安全位")
        ctrl.set_stack_light("off")
        return 0, {
            "cancelled": False,
            "image": str(raw_p10),
            "roi_image": str(roi_path),
            "is_jammed": False,
            "vlm_used": True,
            "reason": reason,
            "infer_sec": round(float(infer_sec), 3),
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    finally:
        if ctrl.buzzer_active:
            try:
                ctrl.set_buzzer(False, label="退出兜底静音蜂鸣器 DO 5=0")
            except Exception:
                pass
        ctrl.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="原子技能 check_tube_jam：P10 料筒口无色偏几何卡料视觉检测"
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，使用离线样本图校验）/ real（真机移至 P10 拍照检测）",
    )
    parser.add_argument(
        "--image",
        type=Path,
        default=None,
        help="仅 dry-run 可选：指定本地 P10 样本图路径（默认自动选用 images/normal 或 images/jammed 样本）",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=pbc.DEFAULT_CONFIG_PATH,
        help=f"配置文件路径（默认：{pbc.DEFAULT_CONFIG_PATH}）",
    )
    parser.add_argument("--json", action="store_true", help="以结构化 JSON 格式输出执行结果")
    args = parser.parse_args()

    out_ctx = contextlib.redirect_stdout(sys.stderr) if args.json else contextlib.nullcontext()
    try:
        with out_ctx:
            code, data = _run_check(args)
        _emit(
            {
                "skill": "check_tube_jam",
                "mode": args.mode,
                "ok": (code == 0),
                "exit_code": code,
                "data": data,
                "error": None if code == 0 else "Tube jam detected at P10",
            },
            args.json,
        )
        return code
    except KeyboardInterrupt:
        _emit(
            {"skill": "check_tube_jam", "mode": args.mode, "ok": False, "exit_code": 130, "data": None, "error": "KeyboardInterrupt"},
            args.json,
        )
        return 130
    except Exception as exc:
        if not args.json:
            print(f"[check_tube_jam 错误] {type(exc).__name__}: {exc}", file=sys.stderr)
        _emit(
            {"skill": "check_tube_jam", "mode": args.mode, "ok": False, "exit_code": 1, "data": None, "error": f"{type(exc).__name__}: {exc}"},
            args.json,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
