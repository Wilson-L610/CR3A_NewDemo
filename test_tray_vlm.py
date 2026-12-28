# -*- coding: utf-8 -*-
import json
import urllib.request
from pathlib import Path

import cv2

IMAGES_DIR = Path(__file__).resolve().parent / "images"
DEBUG_SOM_PATH = IMAGES_DIR / "debug_som.jpg"
SERVER_URL = "http://127.0.0.1:8000/infer"
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

# 固定拍照点 P9 下的裁剪框与 6 圆槽 Set-of-Mark 配置（基于 640x480 原图坐标，与 config/config.json 保持一致）
SOM_CONFIG = {
    "crop_box": [115, 85, 322, 390],  # [x1, y1, x2, y2]，裁去右侧 6 个方槽与周边背景
    "slot_radius": 42,                # 每个圆槽外接轮廓框半宽（像素）
    "color_bgr": [255, 0, 255],       # 洋红色（BGR），避开红/蓝/白/绿/黄等常见物料色
    "slots": {
        "1": [178, 143],
        "2": [271, 143],
        "3": [178, 238],
        "4": [271, 238],
        "5": [178, 333],
        "6": [271, 333],
    },
}


def build_som_image(src_path: Path, dst_path: Path, cfg: dict) -> Path:
    img = cv2.imread(str(src_path))
    if img is None:
        raise RuntimeError(f"无法读取图片: {src_path}")

    x1, y1, x2, y2 = cfg["crop_box"]
    r = int(cfg["slot_radius"])
    color = tuple(int(c) for c in cfg["color_bgr"])

    crop = img[y1:y2, x1:x2].copy()

    for slot_id, (cx, cy) in cfg["slots"].items():
        rx, ry = cx - x1, cy - y1
        # 绘制亮绿色轮廓框
        cv2.rectangle(crop, (rx - r, ry - r), (rx + r, ry + r), color, 2)
        # 在各圆槽左上角边缘绘制编号，不遮挡圆块中心
        label_pos = (rx - r + 4, ry - r + 18)
        cv2.putText(
            crop,
            str(slot_id),
            label_pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 0, 0),
            4,
            cv2.LINE_AA,
        )
        cv2.putText(
            crop,
            str(slot_id),
            label_pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
            cv2.LINE_AA,
        )

    if not cv2.imwrite(str(dst_path), crop):
        raise RuntimeError(f"保存标注图失败: {dst_path}")
    return dst_path.resolve()


# 自动读取 ./images/ 文件夹里最新拍的一张原始托盘 jpg（排除 debug 图与 P10 卡料检测图）
EXCLUDED_NAMES = {DEBUG_SOM_PATH.name, "debug_p10_check.jpg"}
jpgs = sorted(
    (
        p for p in IMAGES_DIR.glob("*.jpg")
        if p.name not in EXCLUDED_NAMES and "p10_check" not in p.name and "p10_recheck" not in p.name
    ),
    key=lambda p: p.stat().st_mtime,
    reverse=True,
)
if not jpgs:
    raise FileNotFoundError(f"{IMAGES_DIR} 里还没有原始照片，请先运行 test_d405.py 按 s 拍一张托盘图")

latest_img = jpgs[0].resolve()
som_img = build_som_image(latest_img, DEBUG_SOM_PATH, SOM_CONFIG)
print(f"使用最新图片: {latest_img}")
print(f"已生成标注图: {som_img}")

prompt = (
    "这张图片已经裁剪出黑色托盘的 6 个圆形凹槽，并用洋红色方框和左上角数字标出了 1 到 6 号槽位。"
    "每个洋红色方框内的圆形凹槽里，要么放有一个圆形物料（请直接识别其实际可见颜色，如红、白、蓝、绿、黄、橙、紫、黑等），要么为空（深黑色空圆槽）。\n"
    "请严格依据每个洋红色方框左上角标注的数字 1~6，逐个判断框内圆槽的真实颜色或是否为空，不要局限于固定几种颜色。\n"
    "只输出严格 JSON 格式，不要输出多余解释或 Markdown 代码块，颜色用简洁中文单字或词（空槽填 空），格式如下：\n"
    '{"layout": "3x2", "slots": {"1": "空或颜色", "2": "空或颜色", "3": "空或颜色", "4": "空或颜色", "5": "空或颜色", "6": "空或颜色"}}'
)

data = json.dumps(
    {"image": str(som_img), "prompt": prompt, "max_tokens": 512},
    ensure_ascii=False,
).encode("utf-8")

req = urllib.request.Request(
    SERVER_URL,
    data=data,
    headers={"Content-Type": "application/json; charset=utf-8"},
    method="POST",
)

with _NO_PROXY_OPENER.open(req, timeout=120) as resp:
    res = json.loads(resp.read().decode("utf-8"))

print(f"\n推理耗时: {res['elapsed_sec']} 秒")
print("模型输出:\n", res["answer"])
