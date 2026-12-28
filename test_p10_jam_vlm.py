# -*- coding: utf-8 -*-
"""
P10 (P_check) 料筒口卡料检测离线批量 VLM 验准脚本

自动遍历正常/卡料对照图目录（优先读取 config 中的 images/p8_ref/{normal,jammed}，
若不存在则自动回退读取 images/{normal,jammed}），逐张调用本地 127.0.0.1:8000 的
Qwen3-VL-4B 执行颜色无关几何状态判定，打印完整结果表并校验是否达到 100% 全对。

运行示例：
  python3.13 test_p10_jam_vlm.py
  python3.13 test_p10_jam_vlm.py --normal-dir images/normal --jammed-dir images/jammed
"""
import argparse
from pathlib import Path
from typing import List, Tuple

import pick_by_color as pbc


def resolve_ref_dir(primary: Path, fallback: Path) -> Path:
    if primary.is_dir() and any(primary.glob("*.jpg")):
        return primary.resolve()
    if fallback.is_dir() and any(fallback.glob("*.jpg")):
        return fallback.resolve()
    raise FileNotFoundError(f"未找到对照图目录：{primary} 或 {fallback}")


def collect_images(normal_dir: Path, jammed_dir: Path) -> List[Tuple[str, Path]]:
    items: List[Tuple[str, Path]] = []
    for label, d in (("normal", normal_dir), ("jammed", jammed_dir)):
        for p in sorted(d.glob("*.jpg")):
            items.append((label, p.resolve()))
    return items


def main() -> int:
    parser = argparse.ArgumentParser(description="P10 料筒口卡料检测 9 张对照图离线批量 VLM 验准")
    parser.add_argument(
        "--config",
        type=Path,
        default=pbc.DEFAULT_CONFIG_PATH,
        help=f"配置文件路径（默认：{pbc.DEFAULT_CONFIG_PATH}）",
    )
    parser.add_argument("--normal-dir", type=Path, default=None, help="正常落料对照图目录")
    parser.add_argument("--jammed-dir", type=Path, default=None, help="筒口卡料对照图目录")
    args = parser.parse_args()

    cfg = pbc.load_config(args.config)
    p8_cfg = cfg.get("p8_check", {})

    health = pbc.check_vlm_health(cfg["vlm"])
    print(f"[VLM] 健康检查通过: {health}")

    normal_dir = (
        args.normal_dir.resolve()
        if args.normal_dir is not None
        else resolve_ref_dir(
            pbc.BASE_DIR / p8_cfg.get("ref_normal_dir", "images/p8_ref/normal"),
            pbc.IMAGES_DIR / "normal",
        )
    )
    jammed_dir = (
        args.jammed_dir.resolve()
        if args.jammed_dir is not None
        else resolve_ref_dir(
            pbc.BASE_DIR / p8_cfg.get("ref_jammed_dir", "images/p8_ref/jammed"),
            pbc.IMAGES_DIR / "jammed",
        )
    )

    items = collect_images(normal_dir, jammed_dir)
    print(f"[数据集] 正常目录: {normal_dir}")
    print(f"[数据集] 卡料目录: {jammed_dir}")
    print(f"[数据集] 总计图片: {len(items)} 张\n")

    header = f"{'文件名':28s} | {'真实标签':8s} | {'判定结果':8s} | {'校验':4s} | {'耗时(s)':7s} | VLM 几何观察依据"
    print(header)
    print("-" * 110)

    passed = 0
    fn_cnt = 0  # 漏报（真实 jammed 判成 normal）
    fp_cnt = 0  # 误报（真实 normal 判成 jammed）
    total_sec = 0.0

    for gt, img_path in items:
        is_jammed, reason, _, elapsed = pbc.detect_p8_tube_jam(img_path, cfg)
        pred = "jammed" if is_jammed else "normal"
        ok = pred == gt
        if ok:
            passed += 1
        elif gt == "jammed":
            fn_cnt += 1
        else:
            fp_cnt += 1
        total_sec += elapsed
        mark = "PASS" if ok else "FAIL"
        print(f"{img_path.name:28s} | {gt:8s} | {pred:8s} | {mark:4s} | {elapsed:7.2f} | {reason}")

    print("-" * 110)
    avg_sec = total_sec / len(items) if items else 0.0
    print(
        f"汇总结果: {passed}/{len(items)} 正确 | 漏报(FN)={fn_cnt} | 误报(FP)={fp_cnt} | "
        f"总耗时={total_sec:.2f}s (均值 {avg_sec:.2f}s/张)"
    )

    if passed == len(items) and len(items) > 0:
        print("[验收通过] 离线批量卡料检测达到 100% 全对（零漏报、零误报）！")
        return 0
    print("[验收未通过] 存在误判，请检查 ROI 或提示词！")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
