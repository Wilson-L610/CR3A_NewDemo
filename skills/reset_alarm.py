# -*- coding: utf-8 -*-
"""
原子技能：reset_alarm
静音蜂鸣器（DO 5 = 0）、关闭放气阀（DO 9 = 0）与红灯、停止履带/推杆输出（不触碰真空 DO 10），
可选经高空防扫筒路径安全退回 P6。
薄封装自 pick_by_color.py 与 load_tray.py，不修改原有核心控制逻辑。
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

import load_tray as lt  # noqa: E402
import pick_by_color as pbc  # noqa: E402


def _emit(payload: dict, as_json: bool) -> None:
    if as_json:
        sys.stdout.write(json.dumps(payload, ensure_ascii=False) + "\n")
        sys.stdout.flush()


def _run_reset(args: argparse.Namespace) -> dict:
    cfg = pbc.load_config(args.config)
    ctrl = pbc.DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    t0 = time.perf_counter()

    try:
        if args.mode == "real":
            move_hint = "并经高空防扫筒路径安全退回 P6" if args.return_p6 else "（机械臂保持原地不动）"
            if not pbc.ask_human_confirm(
                f"\n[reset_alarm/real] 即将连接真机关闭蜂鸣器 DO {cfg['io'].get('buzzer_do', 5)}=0、警示灯与供料输出{move_hint}，"
                "输入 y 确认: "
            ):
                return {"cancelled": True, "returned_p6": False}

        ctrl.connect_and_init()
        if not args.keep_feeder:
            lt.stop_feeder_outputs(ctrl, cfg)
        ctrl.silence_and_reset_alarm(move_to_p6=bool(args.return_p6))
        return {
            "cancelled": False,
            "buzzer_silenced": True,
            "stack_light_off": True,
            "feeder_stopped": not args.keep_feeder,
            "returned_p6": bool(args.return_p6),
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    finally:
        ctrl.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="原子技能 reset_alarm：静音告警、复位放气阀与供料输出，可选高空安全退回 P6"
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ real（真机安全复位）",
    )
    parser.add_argument(
        "--return-p6",
        action="store_true",
        help="复位告警后经高空防扫筒路径安全退回 P6",
    )
    parser.add_argument(
        "--keep-feeder",
        action="store_true",
        help="复位时跳过关闭履带/推杆输出（默认关闭 DO 2/3/4）",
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
            data = _run_reset(args)
        _emit(
            {"skill": "reset_alarm", "mode": args.mode, "ok": True, "exit_code": 0, "data": data, "error": None},
            args.json,
        )
        return 0
    except KeyboardInterrupt:
        _emit(
            {"skill": "reset_alarm", "mode": args.mode, "ok": False, "exit_code": 130, "data": None, "error": "KeyboardInterrupt"},
            args.json,
        )
        return 130
    except Exception as exc:
        if not args.json:
            print(f"[reset_alarm 错误] {type(exc).__name__}: {exc}", file=sys.stderr)
        _emit(
            {"skill": "reset_alarm", "mode": args.mode, "ok": False, "exit_code": 1, "data": None, "error": f"{type(exc).__name__}: {exc}"},
            args.json,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
