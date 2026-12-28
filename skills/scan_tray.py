# -*- coding: utf-8 -*-
"""
原子技能：scan_tray
前往 P9 固定拍照位由 D405 采图，叠加洋红色 1~6 槽 SoM 标注并调用本地 Qwen3-VL-4B 输出各槽颜色。
薄封装自 pick_by_color.py，不修改原有核心逻辑。
"""
import argparse
import contextlib
import json
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import pick_by_color as pbc  # noqa: E402

_DEFAULT_DRY_RUN_SLOTS = {
    "1": "蓝",
    "2": "红",
    "3": "白",
    "4": "绿",
    "5": "蓝",
    "6": "白",
}


def _emit(payload: dict, as_json: bool) -> None:
    if as_json:
        sys.stdout.write(json.dumps(payload, ensure_ascii=False) + "\n")
        sys.stdout.flush()


def _run_scan(args: argparse.Namespace) -> dict:
    cfg = pbc.load_config(args.config)
    ctrl = pbc.DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    t0 = time.perf_counter()

    try:
        if args.mode == "real":
            pbc.check_vlm_health(cfg["vlm"])
            if not pbc.ask_human_confirm(
                f"\n[scan_tray/real] 即将连接真机 ({cfg['robot']['ip']}:{cfg['robot']['dashboard_port']}) "
                "并移动至 P9 拍照位识别托盘颜色，确认工作区净空且急停在手？输入 y 确认: "
            ):
                return {"cancelled": True, "slots": {}, "available_colors": []}

            ctrl.connect_and_init()
            slots = pbc.scan_tray_at_p9(ctrl, cfg, photo_tag="skill_scan")
            ctrl.set_stack_light("off")
            avail_colors, summary = pbc.summarize_tray_slots(slots)
            return {
                "cancelled": False,
                "vlm_used": True,
                "slots": slots,
                "available_colors": avail_colors,
                "summary": summary,
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        # dry-run 模式：模拟运动路径与软限位；优先调用本地 VLM（离线或指定 --mock-slots 时平滑模拟）
        ctrl.connect_and_init()
        ctrl.set_stack_light("yellow")
        ctrl.safe_move_to_p9()
        ctrl._log_plan(f"sleep({float(cfg['safety']['photo_settle_sec'])}s)  # P9 拍照消抖")

        vlm_used = False
        source_image = None
        if args.mock_slots is not None:
            slots = pbc.parse_vlm_slots(args.mock_slots)
        else:
            img_path = args.image.resolve() if args.image is not None else None
            if img_path is None:
                try:
                    img_path = pbc.get_latest_raw_image(pbc.IMAGES_DIR)
                except FileNotFoundError:
                    img_path = None
            if img_path is not None and img_path.is_file():
                source_image = str(img_path)
                try:
                    pbc.check_vlm_health(cfg["vlm"])
                    slots, som_path, _ = pbc.recognize_tray_slots(img_path, cfg)
                    vlm_used = True
                    print(f"[scan_tray/dry-run] 已通过本地 VLM 完成离线图片识别，标注图: {som_path}")
                except ConnectionError:
                    pbc.build_som_image(img_path, pbc.DEBUG_SOM_PATH, cfg["som"])
                    slots = dict(_DEFAULT_DRY_RUN_SLOTS)
                    print("[scan_tray/dry-run] 本地 8000 端口 VLM 未启动，已完成 SoM 预处理校验并返回模拟槽位结果。")
            else:
                slots = dict(_DEFAULT_DRY_RUN_SLOTS)
                print("[scan_tray/dry-run] 未检测到本地原始托盘图，返回默认模拟槽位结果。")

        ctrl.set_stack_light("off")
        avail_colors, summary = pbc.summarize_tray_slots(slots)
        return {
            "cancelled": False,
            "vlm_used": vlm_used,
            "source_image": source_image,
            "slots": slots,
            "available_colors": avail_colors,
            "summary": summary,
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    finally:
        ctrl.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="原子技能 scan_tray：移动至 P9 拍照并通过本地 VLM 识别 1~6 号圆槽颜色"
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ real（真机拍照识别）",
    )
    parser.add_argument(
        "--image",
        type=Path,
        default=None,
        help="仅 dry-run 可选：指定本地托盘图片路径进行离线 SoM 与 VLM 识别",
    )
    parser.add_argument(
        "--mock-slots",
        type=str,
        default=None,
        help='仅 dry-run 可选：传入模拟槽位 JSON，如 \'{"1":"蓝","2":"空","3":"白","4":"红","5":"蓝","6":"空"}\'',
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
            data = _run_scan(args)
        _emit(
            {"skill": "scan_tray", "mode": args.mode, "ok": True, "exit_code": 0, "data": data, "error": None},
            args.json,
        )
        return 0
    except KeyboardInterrupt:
        _emit(
            {"skill": "scan_tray", "mode": args.mode, "ok": False, "exit_code": 130, "data": None, "error": "KeyboardInterrupt"},
            args.json,
        )
        return 130
    except Exception as exc:
        if not args.json:
            print(f"[scan_tray 错误] {type(exc).__name__}: {exc}", file=sys.stderr)
        _emit(
            {"skill": "scan_tray", "mode": args.mode, "ok": False, "exit_code": 1, "data": None, "error": f"{type(exc).__name__}: {exc}"},
            args.json,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
