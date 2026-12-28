# -*- coding: utf-8 -*-
"""
原子技能：feed_tray
从 P5 履带停料位执行异步并行预推装盘（1~6 颗防多推配额锁 + 超时自动停带保护）。
薄封装自 load_tray.py 与 pick_by_color.py，不修改原有核心控制逻辑。
"""
import argparse
import contextlib
import json
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import load_tray as lt  # noqa: E402
import pick_by_color as pbc  # noqa: E402


def _emit(payload: dict, as_json: bool) -> None:
    if as_json:
        sys.stdout.write(json.dumps(payload, ensure_ascii=False) + "\n")
        sys.stdout.flush()


def _run_feed(args: argparse.Namespace) -> dict:
    cfg = pbc.load_config(args.config)
    max_batch = int(cfg["feeder"]["max_batch_count"])
    if not (1 <= args.count <= max_batch):
        raise pbc.SafetyError(
            f"--count={args.count} 超出安全范围 [1, {max_batch}]（硬上限 {pbc.HARD_MAX_LOAD_COUNT}）"
        )

    f_cfg = cfg["feeder"]
    p5 = cfg["poses"]["P5"]
    enable_prefeed = bool(f_cfg.get("enable_parallel_prefeed", True))
    prefeed_delay = float(f_cfg.get("parallel_prefeed_delay_sec", 0.0))

    ctrl = pbc.DobotV4Controller(cfg, dry_run=(args.mode == "dry-run"))
    stop_event = threading.Event()
    push_lock = threading.Lock()
    pushed_count = 0
    prefeed_thread: Optional[threading.Thread] = None
    prefeed_err: List[BaseException] = []

    def claim_push_quota(piece_no: int) -> bool:
        nonlocal pushed_count
        with push_lock:
            if pushed_count >= args.count or pushed_count >= pbc.HARD_MAX_LOAD_COUNT:
                return False
            if piece_no > args.count or piece_no > pbc.HARD_MAX_LOAD_COUNT:
                return False
            pushed_count += 1
            return True

    def launch_prefeed_on_di7_low(next_piece: int) -> None:
        nonlocal prefeed_thread
        if not claim_push_quota(next_piece):
            return
        if ctrl.dry_run:
            ctrl._log_plan(
                f"[DI 7==0 并行预推] 后台启动第 {next_piece}/{args.count} 颗供料（已推 {pushed_count}/{args.count}）"
            )
            return

        def _worker() -> None:
            worker_failed = False
            try:
                if prefeed_delay > 0.0 and stop_event.wait(prefeed_delay):
                    return
                if stop_event.is_set():
                    return
                lt.feed_one_piece(
                    ctrl, cfg, next_piece, args.count,
                    stop_event=stop_event, set_light=False,
                )
            except BaseException as exc:
                worker_failed = True
                if not stop_event.is_set():
                    prefeed_err.append(exc)
            finally:
                if worker_failed or stop_event.is_set():
                    lt.stop_feeder_outputs(ctrl, cfg)

        prefeed_thread = threading.Thread(
            target=_worker, name=f"skill_prefeed_{next_piece}", daemon=True
        )
        prefeed_thread.start()

    t0 = time.perf_counter()
    try:
        if args.mode == "hover-p5":
            if not pbc.ask_human_confirm(
                f"\n[feed_tray/hover-p5] 即将连接真机移至 P5 上方 +{f_cfg['p5_hover_offset_z']:.0f}mm 悬停对准，"
                "不下探、不开真空、不动履带推杆。输入 y 确认: "
            ):
                return {"cancelled": True, "loaded_count": 0, "slots": []}
            ctrl.connect_and_init()
            lt.execute_hover_p5(ctrl, cfg)
            return {
                "cancelled": False,
                "hover_p5_completed": True,
                "p5_pose": p5,
                "elapsed_sec": round(time.perf_counter() - t0, 3),
            }

        if args.mode == "real":
            if not pbc.ask_human_confirm(
                f"\n[feed_tray/real] 即将连接真机执行 {args.count} 颗流水线装盘（P5 -> 槽 1~{args.count}），"
                "请确认托盘空置、工作区净空且急停在手。输入 y 确认: "
            ):
                return {"cancelled": True, "loaded_count": 0, "slots": []}

        ctrl.connect_and_init()
        ctrl.safe_move_to_p6()

        loaded_slots: List[str] = []
        for piece_idx in range(1, args.count + 1):
            slot_id = str(piece_idx)
            if prefeed_thread is not None:
                prefeed_thread.join()
                prefeed_thread = None
                if prefeed_err:
                    raise prefeed_err.pop(0)
            elif ctrl.dry_run and enable_prefeed and piece_idx > 1:
                ctrl._log_plan(f"[流水线交接] 第 {piece_idx}/{args.count} 颗预供料已到位 (DI 7==1)")
            else:
                if not claim_push_quota(piece_idx):
                    raise pbc.SafetyError(f"推料配额异常：piece_idx={piece_idx}, pushed_count={pushed_count}")
                lt.feed_one_piece(ctrl, cfg, piece_idx, args.count, stop_event=stop_event, set_light=True)

            cb = (lambda np=piece_idx + 1: launch_prefeed_on_di7_low(np)) if enable_prefeed else None
            lt.pick_from_p5_and_place(ctrl, cfg, slot_id, on_di7_cleared=cb)
            loaded_slots.append(slot_id)

        lt.stop_feeder_outputs(ctrl, cfg)
        ctrl.set_stack_light("off")
        return {
            "cancelled": False,
            "loaded_count": len(loaded_slots),
            "pushed_count": pushed_count,
            "slots": loaded_slots,
            "parallel_prefeed": enable_prefeed,
            "elapsed_sec": round(time.perf_counter() - t0, 3),
        }
    finally:
        stop_event.set()
        if prefeed_thread is not None and prefeed_thread.is_alive():
            prefeed_thread.join(timeout=3.0)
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
        lt.stop_feeder_outputs(ctrl, cfg)
        ctrl.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="原子技能 feed_tray：CR3A 异步并行预推装盘（P5 -> 托盘 1~6 号槽）"
    )
    parser.add_argument(
        "--count",
        type=int,
        default=6,
        help=f"装盘数量（1~{pbc.HARD_MAX_LOAD_COUNT}，默认 6）",
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "hover-p5", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ hover-p5（仅悬停对准）/ real（真机装盘）",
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
            data = _run_feed(args)
        _emit(
            {"skill": "feed_tray", "mode": args.mode, "ok": True, "exit_code": 0, "data": data, "error": None},
            args.json,
        )
        return 0
    except KeyboardInterrupt:
        _emit(
            {"skill": "feed_tray", "mode": args.mode, "ok": False, "exit_code": 130, "data": None, "error": "KeyboardInterrupt"},
            args.json,
        )
        return 130
    except Exception as exc:
        if not args.json:
            print(f"[feed_tray 错误] {type(exc).__name__}: {exc}", file=sys.stderr)
        _emit(
            {"skill": "feed_tray", "mode": args.mode, "ok": False, "exit_code": 1, "data": None, "error": f"{type(exc).__name__}: {exc}"},
            args.json,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
