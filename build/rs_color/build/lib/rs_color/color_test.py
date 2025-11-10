import cv2
import numpy as np
import pyrealsense2 as rs
import time, os, datetime

# -------- config --------
OUTPUT_IMG = "latest_frame.jpg"       # processed frame (with box/crosshair)
OUTPUT_MASK = "latest_mask.jpg"       # optional: the binary mask (for debugging)
SAVE_MASK = True                      # set False to skip saving mask
UPDATE_SEC = 2                        # update interval (seconds)
JPEG_QUALITY = 90                     # 0–100

# -------- realsense setup --------
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
pipeline.start(config)

# -------- target color & HSV bounds --------
target_rgb = np.uint8([[[47, 255, 0]]])
target_hsv = cv2.cvtColor(target_rgb, cv2.COLOR_RGB2HSV)[0, 0]
h, s, v = map(int, target_hsv)

lower_color = np.array([max(h - 40, 0),   max(s - 200, 25), max(v - 140, 50)], dtype=np.uint8)
upper_color = np.array([min(h + 40, 179), 255, 225],              dtype=np.uint8)

print(f"Tracking HSV range: lower={lower_color}, upper={upper_color}")

# -------- helper: atomic save --------
def atomic_save_jpg(path, img, quality=90):
    tmp = path + ".tmp"
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    with open(tmp, "wb") as f:
        f.write(buf.tobytes())
    os.replace(tmp, path)  # atomic on POSIX

try:
    while True:
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            continue

        frame = np.asanyarray(color_frame.get_data())           # BGR uint8
        hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)          # HSV uint8

        mask = cv2.inRange(hsv, lower_color, upper_color)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        # find largest blob and annotate
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        annotated = frame.copy()
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 500:
                x, y, w, h = cv2.boundingRect(c)
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cx, cy = x + w // 2, y + h // 2
                cv2.circle(annotated, (cx, cy), 5, (255, 0, 0), -1)
                cv2.putText(annotated, f"Pos: ({cx},{cy})", (x, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                print(f"Rectangle x,y,w,h :{x, y, w, h}, center point cx,cy: {cx, cy}")

        # save outputs atomically (overwrite same filenames)
        atomic_save_jpg(OUTPUT_IMG, annotated, JPEG_QUALITY)
        if SAVE_MASK:
            atomic_save_jpg(OUTPUT_MASK, mask, JPEG_QUALITY)

        print(f"[{datetime.datetime.now().strftime('%H:%M:%S')}] updated {OUTPUT_IMG}"
              + (f" & {OUTPUT_MASK}" if SAVE_MASK else ""))

        time.sleep(UPDATE_SEC)

except KeyboardInterrupt:
    print("Stopping...")

finally:
    pipeline.stop()
    print("Pipeline stopped.")
