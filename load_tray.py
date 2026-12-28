# -*- coding: utf-8 -*-
"""
CR3A 异步并行预推装盘（DI 7==0 触发、严防多推）+ P9 交互选色/排序分拣 + P10 卡料检测报警全流程脚本（越疆 V4 SDK）

运行示例：
  python3.13 load_tray.py --count 6 --mode dry-run
  python3.13 load_tray.py --count 6 --interactive-sort --mode dry-run --mock-inputs "先拿蓝色再拿红色;全部"
  python3.13 load_tray.py --count 6 --sort-colors "蓝,其余" --mode dry-run
  python3.13 load_tray.py --mode hover-p5
  python3.13 load_tray.py --count 6 --interactive-sort --mode real
"""
import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

import pick_by_color as pbc

for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        try:
            _stream.reconfigure(line_buffering=True)
        except Exception:
            pass


class FeederTimeoutError(RuntimeError):
    """供料推杆限位或履带到位传感器等待超时。"""


def _stop_pusher(ctrl: pbc.DobotV4Controller, cfg: dict) -> None:
    io_cfg = cfg["io"]
    ctrl.do_instant(int(io_cfg["pusher_run_do"]), 0, label="停止推杆电机")
    ctrl.do_instant(int(io_cfg["pusher_dir_do"]), 0, label="复位推杆方向")


def _start_pusher_forward(ctrl: pbc.DobotV4Controller, cfg: dict) -> None:
    io_cfg = cfg["io"]
    run_do = int(io_cfg["pusher_run_do"])
    dir_do = int(io_cfg["pusher_dir_do"])
    ctrl.do_instant(run_do, 0, label="推杆换向前先停使能")
    ctrl.do_instant(dir_do, 0, label="推杆方向设为前进")
    ctrl.do_instant(run_do, 1, label="推杆前进运行")


def _start_pusher_backward(ctrl: pbc.DobotV4Controller, cfg: dict) -> None:
    io_cfg = cfg["io"]
    run_do = int(io_cfg["pusher_run_do"])
    dir_do = int(io_cfg["pusher_dir_do"])
    ctrl.do_instant(run_do, 0, label="推杆换向前先停使能")
    ctrl.do_instant(dir_do, 1, label="推杆方向设为后退")
    ctrl.do_instant(run_do, 1, label="推杆后退运行")


def stop_feeder_outputs(ctrl: pbc.DobotV4Controller, cfg: dict) -> None:
    """安全复位履带与推杆输出（严禁触碰真空 DO 10）。"""
    if not ctrl.dry_run and ctrl.dashboard is None:
        return
    io_cfg = cfg["io"]
    for idx, label in [
        (int(io_cfg["belt_do"]), "急停/退出关闭履带 DO 4"),
        (int(io_cfg["pusher_run_do"]), "急停/退出关闭推杆 DO 2"),
        (int(io_cfg["pusher_dir_do"]), "急停/退出复位推杆方向 DO 3"),
    ]:
        try:
            ctrl.do_instant(idx, 0, label=label)
        except Exception as exc:
            print(f"  [警告] 复位 {label} 失败: {exc}")


def wait_di_condition(
    ctrl: pbc.DobotV4Controller,
    di_index: int,
    expected: int,
    timeout_sec: float,
    poll_sec: float,
    label: str,
    abort_di: Optional[int] = None,
    abort_val: int = 1,
    stop_event: Optional[threading.Event] = None,
) -> bool:
    """带严格超时的 DI 状态轮询；dry-run 模拟直接满足条件。"""
    if ctrl.dry_run:
        ctrl._log_plan(
            f"wait_di(DI {di_index} == {expected}, timeout={timeout_sec:.1f}s)  # {label}"
        )
        return True

    t0 = time.time()
    while time.time() - t0 <= timeout_sec:
        if stop_event is not None and stop_event.is_set():
            return False
        if abort_di is not None and ctrl.get_di(abort_di, label=f"{label}-提前到达检查") == abort_val:
            return False
        if ctrl.get_di(di_index, label=label) == expected:
            return True
        time.sleep(poll_sec)
    return False


def feed_one_piece(
    ctrl: pbc.DobotV4Controller,
    cfg: dict,
    piece_idx: int,
    total_pieces: int,
    stop_event: Optional[threading.Event] = None,
    set_light: bool = True,
) -> None:
    """严格单件供料：硬防多推校验 -> 推杆回位 -> 推/走料至 DI 7=1 -> 立即停履带并退杆 -> 消抖确认。"""
    if piece_idx < 1 or piece_idx > total_pieces or total_pieces > pbc.HARD_MAX_LOAD_COUNT:
        raise pbc.SafetyError(
            f"供料件数越界拦截：piece_idx={piece_idx}, total_pieces={total_pieces}, 硬上限={pbc.HARD_MAX_LOAD_COUNT}"
        )

    io_cfg = cfg["io"]
    f_cfg = cfg["feeder"]

    belt_do = int(io_cfg["belt_do"])
    hopper_di = int(io_cfg["hopper_has_part_di"])
    scan_di = int(io_cfg["scan_has_part_di"])
    front_di = int(io_cfg["pusher_front_limit_di"])
    back_di = int(io_cfg["pusher_back_limit_di"])

    poll_sec = float(f_cfg["poll_interval_sec"])
    pusher_timeout = float(f_cfg["pusher_limit_timeout_sec"])
    travel_timeout = float(f_cfg["belt_travel_timeout_sec"])
    sweep_timeout = float(f_cfg["belt_sweep_timeout_sec"])
    debounce_cnt = int(f_cfg["scan_debounce_count"])
    max_attempts = int(f_cfg["max_push_attempts_per_piece"])

    print(f"\n[供料 {piece_idx}/{total_pieces}] 开始单件供料 ...")
    if set_light:
        ctrl.set_stack_light("yellow")

    aborted_or_failed = False
    try:
        # 1. 启动前确保推杆处于后限位
        if ctrl.get_di(back_di, label="推杆后限位初始检查", dry_run_value=1) == 0:
            _start_pusher_backward(ctrl, cfg)
            ok_back = wait_di_condition(
                ctrl, back_di, 1, pusher_timeout, poll_sec, "推杆退回后限位",
                stop_event=stop_event,
            )
            _stop_pusher(ctrl, cfg)
            if stop_event is not None and stop_event.is_set():
                aborted_or_failed = True
                return
            if not ok_back:
                raise FeederTimeoutError(
                    f"第 {piece_idx}/{total_pieces} 颗供料前推杆未在 {pusher_timeout:.1f}s 内回到后限位 (DI {back_di})"
                )

        # 2. 若扫描位尚无料，则按“料仓空清扫 / 料仓有料推进”单件供料
        if ctrl.get_di(scan_di, label="扫描位是否有料", dry_run_value=0) == 0:
            arrived = False
            for attempt in range(1, max_attempts + 1):
                if stop_event is not None and stop_event.is_set():
                    aborted_or_failed = True
                    return
                if ctrl.get_di(hopper_di, label="检查料仓余料", dry_run_value=1) == 0:
                    print(f"  [供料] 料仓空(DI {hopper_di}=0)，开启履带清扫通道最多 {sweep_timeout:.1f}s ...")
                    ctrl.do_instant(belt_do, 1, label="开启履带清扫通道")
                    arrived = wait_di_condition(
                        ctrl, scan_di, 1, sweep_timeout, poll_sec, "等待履带清扫物料到达扫描位",
                        stop_event=stop_event,
                    )
                    ctrl.do_instant(belt_do, 0, label="清扫结束关闭履带")
                    if stop_event is not None and stop_event.is_set():
                        aborted_or_failed = True
                        return
                    if not arrived:
                        raise FeederTimeoutError(
                            f"第 {piece_idx}/{total_pieces} 颗供料超时：料仓已空且履带清扫 {sweep_timeout:.1f}s 后扫描位仍无料"
                        )
                    break

                print(f"  [供料] 第 {attempt}/{max_attempts} 次推料 ...")
                ctrl.do_instant(belt_do, 1, label="开启履带送向 P5")
                _start_pusher_forward(ctrl, cfg)
                ok_front = wait_di_condition(
                    ctrl, front_di, 1, pusher_timeout, poll_sec,
                    "等待推杆前限位", abort_di=scan_di, abort_val=1, stop_event=stop_event,
                )
                if stop_event is not None and stop_event.is_set():
                    aborted_or_failed = True
                    return
                scan_now = ctrl.get_di(scan_di, label="前推阶段扫描位检查", dry_run_value=0)

                if not ok_front and scan_now == 0:
                    raise FeederTimeoutError(
                        f"第 {piece_idx}/{total_pieces} 颗推料超时：推杆前限位 DI {front_di} 超过 {pusher_timeout:.1f}s 未到位"
                    )

                # 无论是否提前到扫描位，推杆必须完整退回后限位再停推杆
                _start_pusher_backward(ctrl, cfg)
                ok_back = wait_di_condition(
                    ctrl, back_di, 1, pusher_timeout, poll_sec, "等待推杆退回后限位",
                    stop_event=stop_event,
                )
                _stop_pusher(ctrl, cfg)
                if stop_event is not None and stop_event.is_set():
                    aborted_or_failed = True
                    return
                if not ok_back:
                    raise FeederTimeoutError(
                        f"第 {piece_idx}/{total_pieces} 颗退杆超时：推杆后限位 DI {back_di} 超过 {pusher_timeout:.1f}s 未到位"
                    )

                if scan_now == 1 or ctrl.get_di(scan_di, label="退杆后扫描位检查", dry_run_value=0) == 1:
                    arrived = True
                    break

                if wait_di_condition(
                    ctrl, scan_di, 1, travel_timeout, poll_sec, "等待物料沿履带到达扫描位 P5",
                    stop_event=stop_event,
                ):
                    arrived = True
                    break

            ctrl.do_instant(belt_do, 0, label="物料到位/本轮推料结束立即停履带")
            if stop_event is not None and stop_event.is_set():
                aborted_or_failed = True
                return
            if not arrived:
                raise FeederTimeoutError(
                    f"第 {piece_idx}/{total_pieces} 颗供料失败：连续推料 {max_attempts} 次后扫描位 DI {scan_di} 仍无料"
                )

        # 3. 消抖确认扫描位物料停稳
        if ctrl.dry_run:
            ctrl._log_plan(f"debounce(DI {scan_di} == 1 x {debounce_cnt})  # 确认 P5 物料停稳")
        else:
            stable = 0
            t0 = time.time()
            while stable < debounce_cnt:
                if stop_event is not None and stop_event.is_set():
                    aborted_or_failed = True
                    return
                if time.time() - t0 > pusher_timeout:
                    raise FeederTimeoutError(
                        f"第 {piece_idx}/{total_pieces} 颗物料停稳消抖超时（>{pusher_timeout:.1f}s）"
                    )
                if ctrl.get_di(scan_di, label="扫描位消抖") == 1:
                    stable += 1
                else:
                    stable = 0
                time.sleep(poll_sec)
        print(f"[供料 {piece_idx}/{total_pieces}] 物料已稳停在 P5 扫描位，履带与推杆已停止。")
    except BaseException:
        aborted_or_failed = True
        raise
    finally:
        if aborted_or_failed:
            stop_feeder_outputs(ctrl, cfg)


def pick_from_p5_and_place(
    ctrl: pbc.DobotV4Controller,
    cfg: dict,
    slot_id: str,
    on_di7_cleared: Optional[Callable[[], None]] = None,
) -> None:
    """从 P5 吸取单颗物料并装入托盘指定槽位 1~6；抬离 P5 一检测到 DI 7==0 立即触发回调并行预推下一颗。"""
    f_cfg = cfg["feeder"]
    io_cfg = cfg["io"]
    s_cfg = cfg["safety"]

    p5 = list(cfg["poses"]["P5"])
    p6 = list(cfg["poses"]["P6"])
    slot_pose = pbc.get_slot_pose(cfg, slot_id)

    p5_hover_dz = float(f_cfg["p5_hover_offset_z"])
    p5_pre_dz = float(f_cfg["p5_pre_suck_offset_z"])
    p5_pre_sec = float(f_cfg["p5_pre_suck_sec"])
    p5_lift_dz = float(f_cfg["p5_liftoff_offset_z"])
    tray_hover_dz = float(s_cfg["tray_hover_offset_z"])
    suction_hold_sec = float(s_cfg["suction_hold_sec"])
    place_settle_sec = float(f_cfg["tray_place_settle_sec"])
    place_blow_sec = float(f_cfg["tray_place_blow_sec"])
    post_release_sec = float(f_cfg.get("tray_post_release_sec", 0.35))

    vacuum_do = int(io_cfg["vacuum_do"])
    blow_do = int(io_cfg["blow_do"])
    scan_di = int(io_cfg["scan_has_part_di"])

    p5_hover = [p5[0], p5[1], p5[2] + p5_hover_dz, p5[3], p5[4], p5[5]]
    p5_pre_suck = [p5[0], p5[1], p5[2] + p5_pre_dz, p5[3], p5[4], p5[5]]
    p5_lift = [p5[0], p5[1], p5[2] + p5_lift_dz, p5[3], p5[4], p5[5]]
    slot_hover = [slot_pose[0], slot_pose[1], slot_pose[2] + tray_hover_dz, slot_pose[3], slot_pose[4], slot_pose[5]]

    # 1. P6 -> P5 上方悬停 -> 1cm 预吸 -> 下探 P5 -> 吸起垂直抬升 +100mm
    ctrl.set_stack_light("green")
    ctrl.mov_j(p6, label="P6 安全过渡点")
    ctrl.mov_j(p5_hover, label=f"P5 上方 +{p5_hover_dz:.0f}mm 悬停")
    ctrl.mov_l(p5_pre_suck, label=f"P5 上方 +{p5_pre_dz:.0f}mm 预吸位")
    ctrl.switch_to_suction(label="P5 预吸开启真空吸气")
    ctrl.holding_part = True
    if ctrl.dry_run:
        ctrl._log_plan(f"sleep({p5_pre_sec:.2f}s)  # P5 预吸停留")
    else:
        time.sleep(p5_pre_sec)

    ctrl.mov_l(p5, label=f"P5 垂直下探取料 (Z={p5[2]:.4f})")
    if ctrl.dry_run:
        ctrl._log_plan(f"sleep({suction_hold_sec:.2f}s)  # P5 贴合吸稳")
    else:
        time.sleep(suction_hold_sec)
    ctrl.mov_l(p5_lift, label=f"P5 吸起垂直抬升 +{p5_lift_dz:.0f}mm (Z={p5_lift[2]:.4f})")

    # 2. 确认物料已离开 P5（DI 7 == 0），一确认离位立刻触发并行预推下一颗（无需等回到 P6！）
    if ctrl.dry_run:
        ctrl.get_di(scan_di, label="P5 离位确认(DI 7==0 即触发下一颗并行预推)", dry_run_value=0)
    else:
        if ctrl.get_di(scan_di, label="P5 离位确认") == 1:
            time.sleep(0.25)
            if ctrl.get_di(scan_di, label="P5 离位二次确认") == 1:
                ctrl.set_stack_light("red")
                ctrl.do_instant(vacuum_do, 0, label="P5 空吸关闭真空")
                ctrl.holding_part = False
                ctrl.safe_move_to_p6()
                raise pbc.RobotCommandError(
                    f"槽 {slot_id} 装盘时检测到 P5 空吸（DI {scan_di} 仍为 1），已退回 P6 中止"
                )

    if on_di7_cleared is not None:
        on_di7_cleared()

    # 3. 经 P6 移至托盘槽位上方 +50mm 并垂直放料（此时后台线程已并行推进下一颗物料至 P5）
    ctrl.mov_j(p6, label="经 P6 过渡前往托盘")
    ctrl.mov_j(slot_hover, label=f"托盘槽 {slot_id} 上方 +{tray_hover_dz:.0f}mm 悬停")
    ctrl.mov_l(slot_pose, label=f"托盘槽 {slot_id} 垂直下降放料 (Z={slot_pose[2]:.4f})", strict_sync=True)
    if ctrl.dry_run:
        ctrl._log_plan(f"sleep({place_settle_sec:.2f}s)  # 托盘放料前消抖")
    else:
        time.sleep(place_settle_sec)

    # 关键步骤：托盘放料前明确切换吸气为放气（DO 10=0 -> 换向间隔 -> DO 9=1 持续放气 -> DO 9=0），彻底破真空防挂盘
    ctrl.switch_to_release(place_blow_sec, label=f"托盘槽 {slot_id} 放料")

    if post_release_sec > 0.0:
        if ctrl.dry_run:
            ctrl._log_plan(f"sleep({post_release_sec:.2f}s)  # 托盘槽位放气结束后静止等待圆块落稳")
        else:
            time.sleep(post_release_sec)

    ctrl.mov_l(slot_hover, label=f"托盘槽 {slot_id} 垂直拔出回 +{tray_hover_dz:.0f}mm")
    ctrl.mov_j(p6, label="返回 P6 安全过渡点")


def execute_hover_p5(ctrl: pbc.DobotV4Controller, cfg: dict) -> None:
    """仅移动到 P5 +50mm 悬停对准验证，不下探、不开真空、不动履带推杆。"""
    p5 = list(cfg["poses"]["P5"])
    p6 = list(cfg["poses"]["P6"])
    hover_dz = float(cfg["feeder"]["p5_hover_offset_z"])
    p5_hover = [p5[0], p5[1], p5[2] + hover_dz, p5[3], p5[4], p5[5]]

    ctrl.set_stack_light("yellow")
    ctrl.safe_move_to_p6()
    ctrl.mov_j(p5_hover, label=f"P5 正上方 +{hover_dz:.0f}mm 悬停对准验证（不下探、不吸气）")
    if not ctrl.dry_run:
        input("\n已悬停在 P5 正上方 +50mm，请目视核对吸盘中心是否对准取料位，确认后按回车返回 P6 ...")
    ctrl.mov_j(p6, label="P5 悬停对准验证完成，返回 P6 安全点")
    ctrl.set_stack_light("off")


def run_sort_sequence(
    ctrl: pbc.DobotV4Controller,
    cfg: dict,
    sort_tokens: List[str],
    mock_slots: Optional[Dict[str, str]] = None,
    mock_jam_on_drop: Optional[int] = None,
    mock_jam_rechecks: int = 1,
) -> bool:
    """按给定颜色序列（支持 '其余'/'全部'）依次执行视觉分拣、P10 卡料检测与 Phase 2 复检闭环。"""
    sim_slots = dict(mock_slots) if (ctrl.dry_run and mock_slots is not None) else None
    handled_colors: List[str] = []
    drop_counter = [0]
    latest_slots: Optional[Dict[str, str]] = sim_slots

    for token in sort_tokens:
        raw = token.strip()
        if not raw:
            continue
        if raw in ("其余", "全部", "全清", "清空", "rest", "other", "all"):
            print("\n[全流程分拣] 扫描托盘剩余非空颜色，准备逐色清盘 ...")
            if latest_slots is not None:
                rem_slots = dict(latest_slots)
            else:
                rem_slots = pbc.scan_tray_at_p9(ctrl, cfg, photo_tag="rest_scan")

            remaining_colors: List[str] = []
            for sid in [str(i) for i in range(1, 7)]:
                c = rem_slots[sid]
                if c != "空" and c not in handled_colors and c not in remaining_colors:
                    remaining_colors.append(c)

            if not remaining_colors:
                print("\n[全流程分拣] 托盘已无剩余物料，清盘完成。")
                ctrl.safe_move_to_p6()
                return True

            print(f"[全流程分拣] 识别到剩余待分拣颜色顺序: {remaining_colors}")
            for idx, rem_color in enumerate(remaining_colors):
                handled_colors.append(rem_color)
                override = rem_slots if (idx == 0 or sim_slots is not None or latest_slots is not None) else None
                closed_ok, updated_slots, _ = pbc.run_color_sort_cycle(
                    ctrl, cfg, rem_color,
                    initial_slots_override=override,
                    photo_tag=f"sort_{idx + 1}",
                    mock_jam_on_drop=mock_jam_on_drop,
                    mock_jam_rechecks=mock_jam_rechecks,
                    drop_counter=drop_counter,
                )
                latest_slots = updated_slots
                rem_slots = updated_slots
                if sim_slots is not None:
                    sim_slots = updated_slots
                if not closed_ok:
                    return False
        else:
            target_color = pbc.parse_target_color(raw)
            if target_color in handled_colors:
                continue
            handled_colors.append(target_color)
            closed_ok, updated_slots, _ = pbc.run_color_sort_cycle(
                ctrl, cfg, target_color,
                initial_slots_override=latest_slots,
                photo_tag=f"sort_{len(handled_colors)}",
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
                drop_counter=drop_counter,
            )
            latest_slots = updated_slots
            if sim_slots is not None:
                sim_slots = updated_slots
            if not closed_ok:
                return False

    ctrl.safe_move_to_p6()
    return True


def main() -> int:
    parser = argparse.ArgumentParser(
        description="CR3A 异步并行预推装盘（DI 7==0 触发、最多 6 颗防多推）+ P9 交互选色/排序分拣 + P10 卡料检测脚本"
    )
    parser.add_argument(
        "--count",
        type=int,
        default=6,
        help=f"本批从 P5 装盘数量（1~{pbc.HARD_MAX_LOAD_COUNT}，默认 6）",
    )
    parser.add_argument(
        "--mode",
        choices=["dry-run", "hover-p5", "real"],
        default="dry-run",
        help="运行模式：dry-run（默认，不连真机）/ hover-p5（仅悬停 P5 +50mm 对准）/ real（真机装盘/全流程）",
    )
    parser.add_argument(
        "--sort-colors",
        "--order",
        dest="sort_colors",
        type=str,
        default=None,
        help='可选：装盘完成后串联视觉分拣颜色序列，如 "蓝"、"蓝,白,红,绿"、"蓝,其余"，或传 "ask" 进入 P9 交互式选色询问',
    )
    parser.add_argument(
        "--interactive-sort",
        action="store_true",
        help="装盘完成后前往 P9 拍照识别 1~6 号槽颜色，并暂停交互式询问用户本轮要回收的颜色/顺序（可多轮循环直至清空或退出）",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=pbc.DEFAULT_CONFIG_PATH,
        help=f"配置文件路径（默认：{pbc.DEFAULT_CONFIG_PATH}）",
    )
    parser.add_argument(
        "--mock-slots",
        type=str,
        default=None,
        help="仅 dry-run 可用：模拟装盘完成后 P9 识别到的 1~6 槽位 JSON",
    )
    parser.add_argument(
        "--mock-inputs",
        type=str,
        default=None,
        help='仅 dry-run + --interactive-sort 可用：以分号分隔模拟多轮人工选色输入，如 "先拿蓝色再拿红色;全部"',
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
        help="仅 dry-run + --mock-p10-jam 可用：模拟经过几次 5s 复拍后恢复通畅（默认 1；<=0 表示模拟持续堵塞熔断）",
    )
    args = parser.parse_args()

    cfg = pbc.load_config(args.config)
    max_batch = int(cfg["feeder"]["max_batch_count"])
    if not (1 <= args.count <= max_batch):
        raise pbc.SafetyError(
            f"--count={args.count} 超出安全允许范围 [1, {max_batch}]（代码硬上限 {pbc.HARD_MAX_LOAD_COUNT}）"
        )

    interactive_sort = bool(args.interactive_sort)
    sort_tokens: List[str] = []
    if args.sort_colors:
        if args.sort_colors.strip().lower() in ("ask", "interactive", "交互"):
            interactive_sort = True
        else:
            sort_tokens, _ = pbc.parse_color_sequence(args.sort_colors, available_colors=None)
            if not sort_tokens:
                sort_tokens = [s.strip() for s in args.sort_colors.split(",") if s.strip()]

    mock_slots = (
        pbc.parse_vlm_slots(args.mock_slots)
        if (args.mode == "dry-run" and args.mock_slots is not None)
        else None
    )
    mock_inputs = (
        [s.strip() for s in args.mock_inputs.split(";") if s.strip()]
        if (args.mode == "dry-run" and args.mock_inputs is not None)
        else None
    )
    mock_jam_on_drop = args.mock_p10_jam if args.mode == "dry-run" else None
    mock_jam_rechecks = int(args.mock_p10_jam_rechecks) if args.mode == "dry-run" else 1

    p5 = cfg["poses"]["P5"]
    f_cfg = cfg["feeder"]
    p8_chk = cfg.get("p8_check", {})
    enable_prefeed = bool(f_cfg.get("enable_parallel_prefeed", True))
    prefeed_delay = float(f_cfg.get("parallel_prefeed_delay_sec", 0.0))
    need_sort = interactive_sort or bool(sort_tokens)

    print("=" * 64)
    print(f"运行模式      : {args.mode}")
    print(f"装盘数量      : {args.count} 颗（硬上限 {pbc.HARD_MAX_LOAD_COUNT} 颗，累计推料计数严格拦截第 {args.count + 1} 颗）")
    print(f"P5 取料点     : {pbc.fmt_pose(p5)}")
    print(
        f"坐标系 / 速度 : User={cfg['robot']['user']}, Tool={cfg['robot']['tool']}, "
        f"SpeedFactor={cfg['robot']['speed_factor']}%, P8末段速度={cfg['robot'].get('place_speed_factor') or '跟随全局'}%"
    )
    print(
        f"装盘安全参数  : 传感器超时={f_cfg['pusher_limit_timeout_sec']}s, "
        f"托盘放气(DO {cfg['io']['blow_do']})={f_cfg['tray_place_blow_sec']}s, "
        f"P8放气={cfg['safety']['blow_pulse_sec']}s (硬上限 {pbc.HARD_MAX_BLOW_PULSE_SEC:.2f}s)"
    )
    print(
        f"并行预推触发  : DI {cfg['io']['scan_has_part_di']}==0 立即触发="
        f"{enable_prefeed}, delay={prefeed_delay:.2f}s"
    )
    print(
        f"P10 卡料检测  : enabled={bool(p8_chk.get('enabled', True))}, pose={p8_chk.get('pose_name', 'P10')}, "
        f"堵塞报警=红灯常亮(DO {cfg['io']['light_red_do']})+蜂鸣器{float(p8_chk.get('jam_buzzer_sec', 2.0)):.1f}s(DO {cfg['io'].get('buzzer_do', 5)}), "
        f"每{float(p8_chk.get('jam_recheck_interval_sec', 5.0)):.1f}s自动复拍恢复"
    )
    if interactive_sort:
        sort_mode_desc = "P9 拍照后交互式多轮选色/排序询问"
    elif sort_tokens:
        sort_mode_desc = f"非交互固定序列 {sort_tokens}"
    else:
        sort_mode_desc = "仅装盘，不执行分拣"
    print(f"分拣模式      : {sort_mode_desc}")
    print("=" * 64)

    if need_sort and mock_slots is None:
        try:
            health = pbc.check_vlm_health(cfg["vlm"])
            print(f"[VLM] 健康检查通过: {health}")
        except ConnectionError as exc:
            print(f"[错误] {exc}")
            return 1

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
            msg = (
                f"[防多推硬拦截] 已累计推料 {pushed_count}/{args.count} 颗（硬上限 {pbc.HARD_MAX_LOAD_COUNT}），"
                f"DI {cfg['io']['scan_has_part_di']}==0 后禁止再预推第 {next_piece} 颗！"
            )
            if ctrl.dry_run:
                ctrl._log_plan(msg)
            else:
                print(msg)
            return

        if ctrl.dry_run:
            ctrl._log_plan(
                f"[DI 7==0 并行预推] 检测到物料抬离停料点(DI 7==0)，累计推料计数 {pushed_count}/{args.count}，"
                f"立即后台启动第 {next_piece}/{args.count} 颗推料+履带运转至 DI 7==1 待取"
            )
            return

        def _worker() -> None:
            worker_failed = False
            try:
                if prefeed_delay > 0.0 and stop_event.wait(prefeed_delay):
                    return
                if stop_event.is_set():
                    return
                print(
                    f"\n[DI 7==0 并行预推] 后台立即启动第 {next_piece}/{args.count} 颗供料（已推计数 {pushed_count}/{args.count}）..."
                )
                feed_one_piece(
                    ctrl, cfg, next_piece, args.count,
                    stop_event=stop_event, set_light=False,
                )
            except BaseException as exc:
                worker_failed = True
                if not stop_event.is_set():
                    prefeed_err.append(exc)
            finally:
                if worker_failed or stop_event.is_set():
                    stop_feeder_outputs(ctrl, cfg)

        prefeed_thread = threading.Thread(
            target=_worker, name=f"prefeed_{next_piece}", daemon=True
        )
        prefeed_thread.start()

    try:
        if args.mode == "hover-p5":
            if not pbc.ask_human_confirm(
                f"\n[hover-p5] 即将连接真机并移动至 P5 正上方 +{f_cfg['p5_hover_offset_z']:.0f}mm "
                f"({pbc.fmt_pose([p5[0], p5[1], p5[2] + float(f_cfg['p5_hover_offset_z']), p5[3], p5[4], p5[5]])}) 悬停对准，"
                "不下探、不开真空、不动履带推杆。\n输入 y 确认执行，其他键中止: "
            ):
                print("已人工取消执行。")
                return 0
            ctrl.connect_and_init()
            execute_hover_p5(ctrl, cfg)
            print("\n[hover-p5] P5 +50mm 悬停对准验证完成。")
            return 0

        if args.mode == "real":
            sort_note = f"完成后将执行：{sort_mode_desc}。" if need_sort else "完成后停回 P6。"
            if not pbc.ask_human_confirm(
                f"\n[real] 即将连接真机执行 {args.count} 颗流水线装盘（P5 -> 槽 1~{args.count}），"
                f"确认托盘空置、现场净空且急停在手？{sort_note}\n输入 y 确认执行，其他键中止: "
            ):
                print("已人工取消执行。")
                return 0
            ctrl.connect_and_init()
            ctrl.safe_move_to_p6()
        else:
            print("\n[dry-run] 模拟初始化与流水线装盘路径（含 DI 7==0 并行预推与全路径软限位校验）：")
            ctrl.connect_and_init()
            ctrl.safe_move_to_p6()

        t_all_start = time.perf_counter()
        t_load_start = time.perf_counter()
        for piece_idx in range(1, args.count + 1):
            t_piece_start = time.perf_counter()
            slot_id = str(piece_idx)
            if prefeed_thread is not None:
                if prefeed_thread.is_alive():
                    ctrl.set_stack_light("yellow")
                    print(f"\n[流水线交接] 等待第 {piece_idx}/{args.count} 颗后台预推到位 (DI 7==1) ...", flush=True)
                prefeed_thread.join()
                prefeed_thread = None
                if prefeed_err:
                    raise prefeed_err.pop(0)
                print(f"[流水线交接] 第 {piece_idx}/{args.count} 颗预供料已稳停在 P5，直接取料。", flush=True)
            elif ctrl.dry_run and enable_prefeed and piece_idx > 1:
                ctrl._log_plan(
                    f"[流水线交接] 第 {piece_idx}/{args.count} 颗后台预推已完成 (DI 7==1, DI 10==1)，直接从 P5 取料"
                )
            else:
                if not claim_push_quota(piece_idx):
                    raise pbc.SafetyError(f"推料配额异常：piece_idx={piece_idx}, pushed_count={pushed_count}")
                feed_one_piece(
                    ctrl, cfg, piece_idx, args.count,
                    stop_event=stop_event, set_light=True,
                )

            if enable_prefeed:
                cb = lambda np=piece_idx + 1: launch_prefeed_on_di7_low(np)
            else:
                cb = None
            pick_from_p5_and_place(ctrl, cfg, slot_id, on_di7_cleared=cb)
            dt_piece = time.perf_counter() - t_piece_start
            print(
                f"[装盘 {piece_idx}/{args.count}] 槽 {slot_id} 已装稳（本颗耗时 {dt_piece:.2f}s，累计推料 {pushed_count}/{args.count}）。",
                flush=True,
            )

        stop_feeder_outputs(ctrl, cfg)
        dt_load_total = time.perf_counter() - t_load_start
        print(
            f"\n[装盘完成] 已完成 {args.count} 颗装盘并停止供料（装盘总耗时 {dt_load_total:.2f}s，累计推料严格锁定 {pushed_count}/{args.count}，零多推）。",
            flush=True,
        )

        t_sort_start = time.perf_counter()
        if interactive_sort:
            ok = pbc.run_interactive_sort_loop(
                ctrl, cfg,
                mock_slots=mock_slots,
                mock_inputs=mock_inputs,
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
            )
            if not ok:
                ctrl.set_stack_light("red")
                print("\n[熔断停机] Phase 2 闭环复检触发熔断，机械臂已停回 P6 安全点。", flush=True)
                return 2
            ctrl.set_stack_light("off")
            dt_sort_total = time.perf_counter() - t_sort_start
            dt_all_total = time.perf_counter() - t_all_start
            print(
                f"\n[全流程完成] 装盘 + 交互式视觉分拣 + P10 卡料检测 + Phase 2 复检闭环全部完成。"
                f"\n[总耗时统计] 全流程总耗时 {dt_all_total:.2f}s（装盘 {dt_load_total:.2f}s + 分拣闭环 {dt_sort_total:.2f}s）",
                flush=True,
            )
        elif sort_tokens:
            ok = run_sort_sequence(
                ctrl, cfg, sort_tokens,
                mock_slots=mock_slots,
                mock_jam_on_drop=mock_jam_on_drop,
                mock_jam_rechecks=mock_jam_rechecks,
            )
            if not ok:
                ctrl.set_stack_light("red")
                print("\n[熔断停机] Phase 2 闭环复检触发熔断，机械臂已停回 P6 安全点。", flush=True)
                return 2
            ctrl.set_stack_light("off")
            dt_sort_total = time.perf_counter() - t_sort_start
            dt_all_total = time.perf_counter() - t_all_start
            print(
                f"\n[全流程完成] 装盘 + 视觉分拣 + P10 卡料检测 + Phase 2 复检闭环全部通过，机械臂已返回 P6。"
                f"\n[总耗时统计] 全流程总耗时 {dt_all_total:.2f}s（装盘 {dt_load_total:.2f}s + 分拣闭环 {dt_sort_total:.2f}s）",
                flush=True,
            )
        else:
            ctrl.set_stack_light("off")

        return 0

    except pbc.TubeJamError as exc:
        pbc.handle_jam_alarm_and_wait_reset(ctrl, cfg, exc)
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
                "请人工安全接管机械臂！"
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
                "请人工安全接管机械臂！"
            )
        return 1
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
                ctrl.set_buzzer(False, label="退出兜底关闭蜂鸣器 DO 5=0")
            except Exception:
                pass
        stop_feeder_outputs(ctrl, cfg)
        ctrl.close()


if __name__ == "__main__":
    raise SystemExit(main())
