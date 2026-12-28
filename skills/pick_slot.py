# -*- coding: utf-8 -*-
"""
原子技能：pick_slot
按指定槽位编号或目标颜色从托盘取料放回 P8 存料桶，自动串联 P10 卡料检测自恢复与 P9 抓后视觉复检闭环。
薄封装自 pick_by_color.py，不修改原有核心控制逻辑。
"""
import argparse
import contextlib
import json
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import pick_by_color as pbc  # noqa: E402

_VALID_SLOTS = {"1", "2", "3", "4", "5", "6"}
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


def _parse_slot_list(raw: str) -> List[str]:
    slots: List[str] = []
    for part in raw.replace("，", ",").split(","):
        s = part.strip()
        if not s:
            continue
        if s not in _VALID_SLOTS:
            raise ValueError(f"非法槽位编号 '{s}'，允许范围为 1~6")
        if s not in slots:
            slots.append(s)
    if not slots:
        raise ValueError("--slots 不能为空")
    return slots


def _run_pick(args: argparse.Namespace) -> tuple[int, dict]:
    cfg = pbc.load_config(args.config)
    target_slots: Optional[List[str]] = _parse_slot_list(args.slots) if args.slots else None
    target_color: Optional[str] = pbc.parse_target_color(args.color) if args.color else None

    if target_slots is None and target_color is None:
        if args.mode == "dry-run":
            target_slots = ["1"]
        else:
            raise ValueError("真机/悬停模式下必须至少指定 --slots 或 --color 之一")

    enable_verify = bool(cfg.get("closed_loop", {}).get("enable_post_verify", True)) and (not args.no_verify)
    ctrl = pbc.DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    t0 = time.perf_counter()

    try:
        if args.mode in ("hover-only", "real"):
            need_vlm = (target_slots is None) or (
                args.mode == "real" and (enable_verify or bool(cfg.get("p8_check", {}).get("enabled", True)))
            )
            if need_vlm:
                pbc.check_vlm_health(cfg["vlm"])

            desc = f"槽位 {target_slots}" if target_slots else f"颜色【{target_color}】"
            if not pbc.ask_human_confirm(
                f"\n[pick_slot/{args.mode}] 即将连接真机执行 {desc} 操作（pick_z={cfg['tray']['pick_z']:.4f}mm），"
                "请确认工作区净空且急停在手。输入 y 确认: "
            ):
                return 0, {"cancelled": True, "picked_slots": []}

        ctrl.connect_and_init()

        initial_slots: Dict[str, str]
        if args.mode == "dry-run":
            if args.mock_slots:
                initial_slots = pbc.parse_vlm_slots(args.mock_slots)
            else:
                initial_slots = dict(_DEFAULT_DRY_RUN_SLOTS)
            if target_slots is None and target_color is not None:
                target_slots = [str(i) for i in range(1, 7) if initial_slots[str(i)] == target_color]
        else:
            if target_slots is None and target_color is not None:
                initial_slots = pbc.scan_tray_at_p9(ctrl, cfg, photo_tag="skill_pick_scan")
                target_slots = [str(i) for i in range(1, 7) if initial_slots[str(i)] == target_color]
            else:
                initial_slots = {str(i): ("待取" if str(i) in (target_slots or []) else "空") for i in range(1, 7)}

        assert target_slots is not None
        if not target_slots:
            ctrl.set_stack_light("off")
            return 0, {
                "cancelled": False,
                "target_color": target_color,
                "picked_slots": [],
                "verified": True,
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        if args.mode == "hover-only":
            pbc.execute_hover_only(ctrl, cfg, target_slots)
            return 0, {
                "cancelled": False,
                "hover_slots": target_slots,
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        drop_counter = [0]
        pbc.execute_pick_and_drop(ctrl, cfg, target_slots, drop_counter=drop_counter)

        verified = True
        final_slots = dict(initial_slots)
        if enable_verify and target_color is not None:
            verified, final_slots = pbc.run_post_verify_closed_loop(
                ctrl, cfg, target_color, target_slots, initial_slots, drop_counter=drop_counter
            )
        elif enable_verify and args.mode == "dry-run":
            inferred_color = initial_slots.get(target_slots[0], "目标")
            verified, final_slots = pbc.run_post_verify_closed_loop(
                ctrl, cfg, inferred_color, target_slots, initial_slots, drop_counter=drop_counter
            )
        else:
            for sid in target_slots:
                final_slots[sid] = "空"

        if not verified:
            ctrl.set_stack_light("red")
            return 2, {
                "cancelled": False,
                "target_color": target_color,
                "picked_slots": target_slots,
                "verified": False,
                "final_slots": final_slots,
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        ctrl.set_stack_light("off")
        return 0, {
            "cancelled": False,
            "target_color": target_color,
            "picked_slots": target_slots,
            "verified": True,
            "final_slots": final_slots,
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    except pbc.TubeJamError as exc:
        pbc.handle_jam_alarm_and_wait_reset(ctrl, cfg, exc)
        return 3, {
            "cancelled": False,
            "picked_slots": target_slots or [],
            "jam_slot": exc.slot_id,
            "jam_reason": exc.reason,
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    finally:
        if ctrl.blow_active:
            try:
                ctrl.do_instant(int(cfg["io"]["blow_do"]), 0, label="退出兜底关闭放气阀 DO 9=0")
                ctrl.blow_active = False
            except Exception:
                pass
        if ctrl.buzzer_active:
            try:
                ctrl.set_buzzer(False, label="退出兜底静音蜂鸣器 DO 5=0")
            except Exception:
                pass
        ctrl.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="原子技能 pick_slot：按槽位编号或目标颜色抓取物料放回 P8 料筒并执行闭环复检"
    )
    parser.add_argument(
        "--slots",
        type=str,
        default=None,
        help="目标槽位编号列表（逗号分隔，范围 1~6），例如：1,3 或 5",
    )
    parser.add_argument(
        "--color",
        type=str,
        default=None,
        help="目标颜色或自然语言指令，例如：蓝色、把白色的拿回存料桶",
    )
    parser.add_argument(
        "--no-verify",
        action="store_true",
        help="跳过抓后回 P9 视觉复检阶段",
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "hover-only", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ hover-only（仅悬停对准）/ real（真机抓放）",
    )
    parser.add_argument(
        "--mock-slots",
        type=str,
        default=None,
        help="仅 dry-run 可选：模拟托盘 1~6 槽颜色 JSON",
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
            code, data = _run_pick(args)
        _emit(
            {
                "skill": "pick_slot",
                "mode": args.mode,
                "ok": (code == 0),
                "exit_code": code,
                "data": data,
                "error": None if code == 0 else f"Exited with code {code}",
            },
            args.json,
        )
        return code
    except KeyboardInterrupt:
        _emit(
            {"skill": "pick_slot", "mode": args.mode, "ok": False, "exit_code": 130, "data": None, "error": "KeyboardInterrupt"},
            args.json,
        )
        return 130
    except Exception as exc:
        if not args.json:
            print(f"[pick_slot 错误] {type(exc).__name__}: {exc}", file=sys.stderr)
        _emit(
            {"skill": "pick_slot", "mode": args.mode, "ok": False, "exit_code": 1, "data": None, "error": f"{type(exc).__name__}: {exc}"},
            args.json,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
