import cv2
import numpy as np
import serial
import time

# ================= 配置区（保持你刚才跑通的 IP 和串口名） =================
VIDEO_URL = "http://192.168.1.180:8080/video"
SERIAL_PORT = "COM3"  # 替换为你实际跑通的串口名
# =====================================================================

ser = serial.Serial(SERIAL_PORT, 115200, timeout=0.05)
cap = cv2.VideoCapture(VIDEO_URL)

stable_frames = 0
is_grabbing = False
need_clear_first = False  # 防重复锁：抓完一次后，需等旧物体离开画面才允许下次抓取

def pixel_to_servo_angles(cx, cy, frame_w, frame_h):
    base_angle = int(np.interp(cx, [0, frame_w], [150, 30]))
    shoulder_angle = int(np.interp(cy, [0, frame_h], [140, 170]))
    elbow_angle = int(np.interp(cy, [0, frame_h], [120, 70]))
    grip_close_angle = 65
    return base_angle, shoulder_angle, elbow_angle, grip_close_angle

print("视觉系统已启动！放入红色物体自动抓取；抓完后移走物体或放新物体继续，按【空格】可强制抓一次，按【Q】退出。")

while True:
    if ser.in_waiting:
        line = ser.readline().decode('utf-8', errors='ignore').strip()
        if line == "DONE":
            print("--> 机械臂已完成一次抓取并归位！等待新目标...")
            is_grabbing = False
            stable_frames = 0
            need_clear_first = True  # 开启防重复锁

    ret, frame = cap.read()
    if not ret:
        time.sleep(0.2)
        continue

    frame = cv2.resize(frame, (640, 480))
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    mask1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
    mask2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
    mask = cv2.morphologyEx(mask1 | mask2, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    target_angles = None
    has_object = False

    if contours:
        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) > 1000:
            has_object = True
            x, y, w, h = cv2.boundingRect(largest)
            cx, cy = x + w // 2, y + h // 2
            target_angles = pixel_to_servo_angles(cx, cy, 640, 480)

            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 6, (255, 0, 0), -1)
            cv2.putText(frame, f"Target: {target_angles}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

            if not is_grabbing and not need_clear_first:
                stable_frames += 1
                cv2.putText(frame, f"Locking: {stable_frames}/20", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 0), 2)
                if stable_frames >= 20:
                    cmd = f"#{target_angles[0]},{target_angles[1]},{target_angles[2]},{target_angles[3]}!\n"
                    ser.write(cmd.encode('utf-8'))
                    print(f"发送抓取指令: {cmd.strip()}")
                    is_grabbing = True
            elif need_clear_first:
                cv2.putText(frame, "Remove old object to reset!", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)

    if not has_object:
        stable_frames = 0
        need_clear_first = False  # 画面清空后自动解除锁定，准备迎接下一个物体

    status_text = "STATUS: GRABBING..." if is_grabbing else ("STATUS: WAIT CLEAR" if need_clear_first else "STATUS: READY")
    cv2.putText(frame, status_text, (10, 460), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv2.imshow("Android Vision Auto-Grab", frame)
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord(' ') and target_angles and not is_grabbing:
        cmd = f"#{target_angles[0]},{target_angles[1]},{target_angles[2]},{target_angles[3]}!\n"
        ser.write(cmd.encode('utf-8'))
        print(f"手动空格触发抓取: {cmd.strip()}")
        is_grabbing = True

cap.release()
ser.close()
cv2.destroyAllWindows()


