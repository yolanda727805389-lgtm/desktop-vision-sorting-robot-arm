
import cv2
import numpy as np
import serial
import time

# ================= 配置区 =================

BASE_URL = "http://192.168.1.180:8080"
VIDEO_URL = f"{BASE_URL}/video"

SERIAL_PORT = "COM3"
BAUDRATE = 115200

# 连续识别稳定帧数
STABLE_FRAMES = 10

# 最小红色区域面积
MIN_AREA = 1200

# 视觉映射参数：需要实际标定
BASE_K = 20.0
ARM_K = 12.0

# 机械臂初始角度
BASE_HOME = 90.0
ARM_HOME = 150.0
FOREARM_HOME = 90.0

# 角度限制
BASE_MIN, BASE_MAX = 0.0, 180.0
ARM_MIN, ARM_MAX = 120.0, 180.0
FOREARM_MIN, FOREARM_MAX = 0.0, 180.0


# ================= 工具函数 =================

def clamp(value, low, high):
    return max(low, min(high, value))


def log(message):
    print(time.strftime("[%H:%M:%S]"), message)


def send_cmd(ser, cmd):

    if ser is None or not ser.is_open:
        return False

    try:
        ser.write((cmd + "\n").encode("ascii"))
        ser.flush()

        log(f"TX -> {cmd}")

        return True

    except Exception as e:

        log(f"串口发送失败: {e}")

        return False


def read_serial(ser):

    messages = []

    try:

        while ser.in_waiting:

            line = ser.readline().decode(
                "ascii", errors="ignore"
            ).strip()

            if line:

                log(f"MCU -> {line}")
                messages.append(line)

    except Exception as e:

        log(f"串口读取错误: {e}")

    return messages


# ================= 红色物体识别 =================

def detect_red(frame):

    hsv = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2HSV
    )

    lower_red1 = np.array([0, 80, 60])
    upper_red1 = np.array([10, 255, 255])

    lower_red2 = np.array([170, 80, 60])
    upper_red2 = np.array([180, 255, 255])

    mask1 = cv2.inRange(
        hsv,
        lower_red1,
        upper_red1
    )

    mask2 = cv2.inRange(
        hsv,
        lower_red2,
        upper_red2
    )

    mask = cv2.bitwise_or(mask1, mask2)

    kernel = np.ones((5, 5), np.uint8)

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        kernel
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        kernel
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        return None, mask

    contour = max(
        contours,
        key=cv2.contourArea
    )

    area = cv2.contourArea(contour)

    if area < MIN_AREA:
        return None, mask

    M = cv2.moments(contour)

    if M["m00"] == 0:
        return None, mask

    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])

    x, y, w, h = cv2.boundingRect(contour)

    return {
        "center": (cx, cy),
        "box": (x, y, w, h),
        "area": area
    }, mask


# ================= 绝对角度计算 =================

def calculate_target_angles(cx, cy, width, height):

    image_cx = width / 2.0
    image_cy = height / 2.0

    dx = cx - image_cx
    dy = cy - image_cy

    err_x = dx / image_cx
    err_y = dy / image_cy

    base = BASE_HOME - err_x * BASE_K
    arm = ARM_HOME - err_y * ARM_K

    # 目前小臂暂时固定
    forearm = FOREARM_HOME

    base = clamp(
        base,
        BASE_MIN,
        BASE_MAX
    )

    arm = clamp(
        arm,
        ARM_MIN,
        ARM_MAX
    )

    forearm = clamp(
        forearm,
        FOREARM_MIN,
        FOREARM_MAX
    )

    return base, arm, forearm


# ================= 图像文字显示 =================

def draw_text(frame, text, x, y,
              color=(255, 255, 255),
              scale=0.7):

    cv2.putText(
        frame,
        text,
        (x, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        2
    )


def draw_target_info(frame, target_angles, status):

    base, arm, forearm = target_angles

    # 左上角位置显示区域
    draw_text(
        frame,
        "TARGET POSITION",
        30, 110,
        (0, 255, 255),
        0.8
    )

    draw_text(
        frame,
        f"BASE:    {base:.1f} deg",
        30, 145,
        (0, 255, 0)
    )

    draw_text(
        frame,
        f"ARM:     {arm:.1f} deg",
        30, 180,
        (0, 255, 0)
    )

    draw_text(
        frame,
        f"FOREARM: {forearm:.1f} deg",
        30, 215,
        (0, 255, 0)
    )

    draw_text(
        frame,
        f"STATUS: {status}",
        30, 250,
        (0, 255, 255)
    )


# ================= 主程序 =================

def main():

    ser = None
    cap = None

    stable_count = 0

    # READY：等待空格键
    # SCAN：识别红色物体
    # WAIT：等待MCU完成抓取
    state = "READY"

    # 最近一次发送的目标角度
    last_target_angles = None

    # 发送状态
    send_status = "NOT SENT"

    try:

        # ================= 连接串口 =================

        log("正在连接串口...")

        ser = serial.Serial(
            SERIAL_PORT,
            BAUDRATE,
            timeout=0.02
        )

        time.sleep(2)

        ser.reset_input_buffer()

        send_cmd(ser, "PING")

        time.sleep(0.2)

        read_serial(ser)

        send_cmd(ser, "AUTO:1")

        # ================= 连接摄像头 =================

        log("正在连接摄像头...")

        cap = cv2.VideoCapture(VIDEO_URL)

        if not cap.isOpened():

            raise RuntimeError(
                "摄像头连接失败"
            )

        log("系统启动完成")
        log("按 SPACE 开始识别红色物体")

        # ================= 主循环 =================

        while True:

            ret, frame = cap.read()

            if not ret:

                log("摄像头读取失败")

                time.sleep(0.1)

                continue

            height, width = frame.shape[:2]

            # 画面中心
            cx_screen = width // 2
            cy_screen = height // 2

            cv2.drawMarker(
                frame,
                (cx_screen, cy_screen),
                (255, 255, 0),
                cv2.MARKER_CROSS,
                25,
                2
            )

            # 红色识别
            # Mask只在内部使用，不显示窗口
            result, mask = detect_red(frame)

            # 读取MCU消息
            messages = read_serial(ser)

            # ================= 检测框显示 =================

            if result is not None:

                cx, cy = result["center"]

                x, y, w, h = result["box"]

                cv2.rectangle(
                    frame,
                    (x, y),
                    (x + w, y + h),
                    (0, 255, 0),
                    2
                )

                cv2.circle(
                    frame,
                    (cx, cy),
                    6,
                    (0, 0, 255),
                    -1
                )

                draw_text(
                    frame,
                    f"RED OBJECT: ({cx},{cy})",
                    30, 80,
                    (0, 255, 0)
                )

            # ================= 等待MCU完成 =================

            if state == "WAIT":

                draw_text(
                    frame,
                    "ROBOT WORKING",
                    30, 50,
                    (0, 255, 255),
                    0.9
                )

                if "DONE:CYCLE" in messages:

                    log("完整抓取和回位完成")

                    state = "READY"

                    stable_count = 0

                    send_status = "CYCLE DONE"

            # ================= 空格触发识别 =================

            elif state == "SCAN":

                if result is None:

                    stable_count = 0

                    draw_text(
                        frame,
                        "SEARCHING RED OBJECT...",
                        30, 50,
                        (0, 165, 255)
                    )

                else:

                    cx, cy = result["center"]

                    stable_count += 1

                    draw_text(
                        frame,
                        f"STABLE: {stable_count}/{STABLE_FRAMES}",
                        30, 50,
                        (0, 255, 0)
                    )

                    # 达到稳定帧数
                    if stable_count >= STABLE_FRAMES:

                        base, arm, forearm = (
                            calculate_target_angles(
                                cx,
                                cy,
                                width,
                                height
                            )
                        )

                        cmd = (
                            f"POS:{base:.1f},"
                            f"{arm:.1f},"
                            f"{forearm:.1f}"
                        )

                        log(
                            f"目标角度 BASE={base:.1f}, "
                            f"ARM={arm:.1f}, "
                            f"FOREARM={forearm:.1f}"
                        )

                        # 保存角度，用于显示在图像上
                        last_target_angles = (
                            base,
                            arm,
                            forearm
                        )

                        # 发送一次
                        if send_cmd(ser, cmd):

                            state = "WAIT"

                            send_status = "SENT"

                            log(
                                "位置已发送，等待MCU完成抓取"
                            )

                        else:

                            state = "READY"

                            send_status = "SEND FAILED"

                        stable_count = 0

            # ================= 显示最近一次发送位置 =================

            if last_target_angles is not None:

                draw_target_info(
                    frame,
                    last_target_angles,
                    send_status
                )

            # ================= 状态显示 =================

            draw_text(
                frame,
                f"STATE: {state}",
                30,
                height - 65,
                (255, 255, 255),
                0.8
            )

            if state == "READY":

                draw_text(
                    frame,
                    "PRESS SPACE TO DETECT",
                    30,
                    height - 30,
                    (0, 255, 0),
                    0.8
                )

            elif state == "SCAN":

                draw_text(
                    frame,
                    "DETECTING...",
                    30,
                    height - 30,
                    (0, 255, 255),
                    0.8
                )

            elif state == "WAIT":

                draw_text(
                    frame,
                    "WAITING FOR MCU...",
                    30,
                    height - 30,
                    (0, 255, 255),
                    0.8
                )

            # 只显示摄像头原始画面
            cv2.imshow(
                "Robot Arm Vision",
                frame
            )

            # 不再显示 Red Mask 窗口

            key = cv2.waitKey(1) & 0xFF

            # ================= 按键控制 =================

            # Q：退出
            if key == ord("q"):

                break

            # SPACE：开始新一轮识别
            if key == 32:

                if state == "READY":

                    state = "SCAN"

                    stable_count = 0

                    send_status = "DETECTING"

                    log(
                        "收到空格键，开始识别红色物体"
                    )

                elif state == "WAIT":

                    log(
                        "机械臂仍在工作，请等待完成"
                    )

                elif state == "SCAN":

                    log(
                        "正在识别，请稍候"
                    )

            # H：回HOME
            if key == ord("h"):

                if state != "WAIT":

                    send_cmd(ser, "HOME")

                    log("已发送HOME命令")

                    state = "READY"

                    stable_count = 0

                    send_status = "HOME REQUESTED"

                else:

                    log(
                        "机械臂正在执行抓取，暂不发送HOME"
                    )

            # R：取消当前识别，回到等待空格
            if key == ord("r"):

                if state != "WAIT":

                    state = "READY"

                    stable_count = 0

                    send_status = "RESET"

                    log(
                        "识别状态已重置，请按空格重新识别"
                    )

                else:

                    log(
                        "机械臂正在工作，不能重置当前周期"
                    )

    except KeyboardInterrupt:

        log("用户停止程序")

    except Exception as e:

        log(f"程序错误: {e}")

    finally:

        if ser and ser.is_open:

            send_cmd(ser, "AUTO:0")

            ser.close()

        if cap:

            cap.release()

        cv2.destroyAllWindows()

        log("程序已退出")


if __name__ == "__main__":

    main()
