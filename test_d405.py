import os
import time
import pyrealsense2 as rs
import numpy as np
import cv2

pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

pipeline.start(config)
align = rs.align(rs.stream.color)

try:
    print("D405 已启动：按 s 保存彩图，按 q 退出")
    while True:
        frames = pipeline.wait_for_frames()
        aligned = align.process(frames)
        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if not color_frame or not depth_frame:
            continue

        color_img = np.asanyarray(color_frame.get_data())
        h, w, _ = color_img.shape
        cx, cy = w // 2, h // 2
        dist_mm = depth_frame.get_distance(cx, cy) * 1000

        display = color_img.copy()
        cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
        cv2.putText(
            display,
            f"Center: {dist_mm:.1f} mm",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 255, 0),
            2,
        )
        cv2.imshow("D405 Test", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            save_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "images")
            os.makedirs(save_dir, exist_ok=True)
            filename = os.path.join(save_dir, f"d405_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
            ok = cv2.imwrite(filename, color_img)
            if ok:
                print(f"已保存 {filename}, 中心距离: {dist_mm:.1f} mm")
            else:
                print("保存失败！检查图像数据")
        elif key == ord("q"):
            break
finally:
    pipeline.stop()
    cv2.destroyAllWindows()