import cv2
import numpy as np
import serial
import time

# ================= 配置区 =================

BASE_URL = "http://192.168.1.180:8080"
VIDEO_URL = f"{BASE_URL}/video"

SERIAL_PORT = "COM3"
BAUDRATE = 115200
SERIAL_TIMEOUT = 0.02
SERIAL_WRITE_TIMEOUT = 0.5

RECONNECT_INTERVAL = 3.0
STABLE_FRAMES = 10
MIN_AREA = 1200

# 视觉映射参数（保持原来的映射方式）
BASE_K = 20.0
ARM_K = 12.0

# 视觉映射参考角度
BASE_HOME = 90.0
ARM_HOME = 150.0
FOREARM_HOME = 90.0

# 必须与当前 MCU 的角度限制一致
BASE_MIN, BASE_MAX = 0.0, 180.0
ARM_MIN, ARM_MAX = 100.0, 150.0
FOREARM_MIN, FOREARM_MAX = 0.0, 180.0

# 通信/任务超时
PING_TIMEOUT = 2.0       # 等待 PONG
POS_ACK_TIMEOUT = 2.0    # 发送 POS 后等待 OK:POS
CYCLE_TIMEOUT = 60.0     # 等待整个抓取和回位完成，可按实际动作时间调整


# ================= 工具函数 =================

def clamp(value, low, high):
    return max(low, min(high, value))


def log(message):
    print(time.strftime("[%H:%M:%S]"), message)


def close_serial(ser):
    if ser is not None:
        try:
            if ser.is_open:
                ser.close()
        except Exception:
            pass


def open_serial():
    """打开串口。不要清空输入缓冲区，以免丢掉 MCU 上电时发出的 MODE 消息。"""
    try:
        ser = serial.Serial(
            port=SERIAL_PORT,
            baudrate=BAUDRATE,
            timeout=SERIAL_TIMEOUT,
            write_timeout=SERIAL_WRITE_TIMEOUT
        )
        time.sleep(0.2)
        log(f"串口连接成功: {SERIAL_PORT}")
        return ser
    except Exception as e:
        log(f"串口连接失败: {e}")
        return None


def send_cmd(ser, cmd):
    """True 只代表数据写入串口，不代表 MCU 已经接受命令。"""
    if ser is None:
        return False

    try:
        if not ser.is_open:
            return False

        data = (cmd + "\n").encode("ascii")
        written = ser.write(data)
        if written != len(data):
            log(f"串口发送不完整: {cmd}")
            return False

        ser.flush()
        log(f"TX -> {cmd}")
        return True

    except Exception as e:
        log(f"串口发送失败: {e}")
        return False


def read_serial(ser, rx_buffer):
    """使用持久化缓冲区按换行符拆分消息，避免一条消息被分段接收。"""
    messages = []

    if ser is None:
        return messages, True, bytearray()

    try:
        if not ser.is_open:
            return messages, True, bytearray()

        waiting = ser.in_waiting
        if waiting:
            rx_buffer.extend(ser.read(waiting))

        while b"\n" in rx_buffer:
            raw_line, _, remaining = rx_buffer.partition(b"\n")
            rx_buffer = bytearray(remaining)
            line = raw_line.decode("ascii", errors="ignore").strip("\r \t\x00")
            if line:
                log(f"MCU -> {line}")
                messages.append(line)

        # 防止异常数据导致缓冲区无限增长
        if len(rx_buffer) > 1024:
            log("串口接收缓冲区过长，已清空异常数据")
            rx_buffer.clear()

        return messages, False, rx_buffer

    except Exception as e:
        log(f"串口读取失败，连接可能已中断: {e}")
        return messages, True, bytearray()


# ================= 红色物体识别 =================

def detect_red(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower_red1 = np.array([0, 80, 60])
    upper_red1 = np.array([10, 255, 255])
    lower_red2 = np.array([170, 80, 60])
    upper_red2 = np.array([180, 255, 255])

    mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
    mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
    mask = cv2.bitwise_or(mask1, mask2)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        return None, mask

    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if area < MIN_AREA:
        return None, mask

    moments = cv2.moments(contour)
    if moments["m00"] == 0:
        return None, mask

    cx = int(moments["m10"] / moments["m00"])
    cy = int(moments["m01"] / moments["m00"])
    x, y, w, h = cv2.boundingRect(contour)

    return {"center": (cx, cy), "box": (x, y, w, h), "area": area}, mask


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
    forearm = FOREARM_HOME  # 小臂暂时固定

    base = clamp(base, BASE_MIN, BASE_MAX)
    arm = clamp(arm, ARM_MIN, ARM_MAX)
    forearm = clamp(forearm, FOREARM_MIN, FOREARM_MAX)

    return base, arm, forearm


# ================= 图像文字显示 =================

def draw_text(frame, text, x, y, color=(255, 255, 255), scale=0.7):
    cv2.putText(
        frame, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
        scale, color, 2
    )


def draw_target_info(frame, target_angles, status):
    base, arm, forearm = target_angles
    draw_text(frame, "TARGET POSITION", 30, 110, (0, 255, 255), 0.8)
    draw_text(frame, f"BASE:    {base:.1f} deg", 30, 145, (0, 255, 0))
    draw_text(frame, f"ARM:     {arm:.1f} deg", 30, 180, (0, 255, 0))
    draw_text(frame, f"FOREARM: {forearm:.1f} deg", 30, 215, (0, 255, 0))
    draw_text(frame, f"STATUS: {status}", 30, 250, (0, 255, 255))


# ================= 主程序 =================

def main():
    ser = None
    cap = None
    rx_buffer = bytearray()

    stable_count = 0
    state = "LINK_LOST"
    control_mode = "UNKNOWN"
    link_confirmed = False
    pong_received = False

    last_target_angles = None
    send_status = "NOT SENT"

    last_reconnect_time = 0.0
    ping_sent_time = 0.0
    pos_sent_time = 0.0
    cycle_started_time = 0.0

    try:
        # ---------- 初次连接 ----------
        log("正在连接串口...")
        ser = open_serial()

        if ser is not None:
            rx_buffer.clear()
            if send_cmd(ser, "PING"):
                ping_sent_time = time.time()
                send_status = "WAITING FOR MCU"
            else:
                close_serial(ser)
                ser = None
        else:
            log("串口未连接，程序将继续尝试重连")

        # ---------- 摄像头 ----------
        log("正在连接摄像头...")
        cap = cv2.VideoCapture(VIDEO_URL)
        if not cap.isOpened():
            raise RuntimeError("摄像头连接失败")

        log("摄像头连接成功")
        log("按 SPACE 开始识别红色物体")
        log("按 H 请求回 HOME；完成后检查机械臂，再按 R 确认")
        log("按 R 可在检查机械臂状态后恢复；按 Q 退出")
        log("注意：程序不会自动发送 AUTO:1，需确认 MCU 当前模式为 AUTO")

        # ---------- 主循环 ----------
        while True:
            now = time.time()

            # ---------- 串口重连 ----------
            if ser is None and now - last_reconnect_time >= RECONNECT_INTERVAL:
                last_reconnect_time = now
                log("尝试重新连接串口...")
                new_ser = open_serial()

                if new_ser is not None:
                    ser = new_ser
                    rx_buffer.clear()
                    link_confirmed = False
                    pong_received = False
                    control_mode = "UNKNOWN"
                    if send_cmd(ser, "PING"):
                        ping_sent_time = now
                        state = "LINK_LOST"
                        send_status = "RECONNECTED - CHECK MODE"
                        log("已重新连接并发送 PING；请观察 MCU 模式消息")
                    else:
                        close_serial(ser)
                        ser = None

            # ---------- 读取串口消息 ----------
            messages = []
            if ser is not None:
                messages, serial_error, rx_buffer = read_serial(ser, rx_buffer)
                if serial_error:
                    close_serial(ser)
                    ser = None
                    rx_buffer.clear()
                    link_confirmed = False
                    pong_received = False
                    control_mode = "UNKNOWN"
                    stable_count = 0
                    if state in ("WAIT_ACK", "WAIT"):
                        state = "NEEDS_CHECK"
                        send_status = "LINK LOST - CHECK ROBOT"
                    elif state == "SCAN":
                        state = "LINK_LOST"
                        send_status = "SERIAL ERROR"
                    else:
                        state = "LINK_LOST"
                    log("串口已断开；无法确认机械臂是否完成任务")

            # ---------- 处理 MCU 消息 ----------
            for message in messages:
                if message == "PONG":
                    pong_received = True
                    link_confirmed = True
                    log("MCU通信握手成功")
                    if control_mode == "UNKNOWN":
                        log("尚未收到 MODE 状态；请拨动一次 MCU 模式按键，让 MCU 回报当前模式")

                elif message == "MODE:AUTO":
                    control_mode = "AUTO"
                    log("当前控制模式: AUTO")
                    if state == "SCAN":
                        send_status = "AUTO MODE"

                elif message == "MODE:MANUAL":
                    control_mode = "MANUAL"
                    log("当前控制模式: MANUAL")
                    if state == "SCAN":
                        state = "READY"
                        stable_count = 0
                        send_status = "MANUAL MODE"
                    elif state in ("WAIT_ACK", "WAIT"):
                        state = "NEEDS_CHECK"
                        send_status = "MODE CHANGED - CHECK ROBOT"
                        log("任务期间收到 MANUAL 模式消息，不能将其当作抓取完成")

                elif message == "OK:POS":
                    if state == "WAIT_ACK":
                        state = "WAIT"
                        cycle_started_time = time.time()
                        send_status = "MCU ACCEPTED - WORKING"
                        log("MCU已接受POS命令，开始等待完整抓取和回位")
                    else:
                        log("收到 OK:POS，但当前不在 WAIT_ACK 状态")

                elif message in (
                    "MOVING_TO_TARGET", "GRABBING", "MOVING_TO_PLACE",
                    "RELEASING", "RETURNING"
                ):
                    log(f"机械臂进度: {message}")
                    send_status = message

                elif message == "DONE:CYCLE":
                    log("MCU报告：抓取流程及回位完成")
                    if state == "WAIT":
                        state = "READY"
                        stable_count = 0
                        send_status = "CYCLE DONE"
                    else:
                        log("收到非当前任务的 DONE:CYCLE，未改变程序状态")

                elif message.startswith("ERR:"):
                    log(f"MCU拒绝或报告错误: {message}")
                    send_status = message

                    if state == "WAIT_ACK":
                        if message in ("ERR:BUSY", "ERR:BUSY_MODE"):
                            state = "NEEDS_CHECK"
                            log("MCU报告忙碌，可能已有其他动作；请检查机械臂")
                        else:
                            state = "READY"
                            stable_count = 0
                            log("本次POS未被接受，请检查角度、模式和MCU错误信息")

                    elif state == "WAIT":
                        state = "NEEDS_CHECK"
                        log("任务执行期间出现错误，不能假设机械臂已停止或已完成")

            # ---------- 超时检查 ----------
            now = time.time()
            if ser is not None and not pong_received and ping_sent_time > 0:
                if now - ping_sent_time > PING_TIMEOUT:
                    log("等待 PONG 超时；请检查 MCU、串口和波特率")
                    close_serial(ser)
                    ser = None
                    rx_buffer.clear()
                    link_confirmed = False
                    control_mode = "UNKNOWN"
                    state = "LINK_LOST"
                    send_status = "PING TIMEOUT"

            if state == "WAIT_ACK" and now - pos_sent_time > POS_ACK_TIMEOUT:
                state = "NEEDS_CHECK"
                send_status = "POS ACK TIMEOUT"
                log("等待 OK:POS 超时。没有自动重发，避免重复触发机械臂")

            if state == "WAIT" and now - cycle_started_time > CYCLE_TIMEOUT:
                state = "NEEDS_CHECK"
                send_status = "CYCLE TIMEOUT"
                log("等待 DONE:CYCLE 超时；请检查机械臂实际位置，不要自动重发命令")

            # ---------- 读取摄像头 ----------
            ret, frame = cap.read()
            if not ret:
                log("摄像头读取失败")
                time.sleep(0.1)
                continue

            height, width = frame.shape[:2]
            cx_screen = width // 2
            cy_screen = height // 2

            cv2.drawMarker(
                frame, (cx_screen, cy_screen), (255, 255, 0),
                cv2.MARKER_CROSS, 25, 2
            )

            result, mask = detect_red(frame)

            # ---------- 绘制识别结果 ----------
            if result is not None:
                cx, cy = result["center"]
                x, y, w, h = result["box"]
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(frame, (cx, cy), 6, (0, 0, 255), -1)
                draw_text(frame, f"RED OBJECT: ({cx},{cy})", 30, 80, (0, 255, 0))

            # ---------- 状态逻辑 ----------
            if state == "LINK_LOST":
                draw_text(frame, "SERIAL LINK / MODE NOT CONFIRMED", 30, 50, (0, 0, 255), 0.65)
                draw_text(frame, "Reconnect, confirm MCU mode, then press R", 30, 85, (0, 0, 255), 0.55)

            elif state == "NEEDS_CHECK":
                draw_text(frame, "CHECK ROBOT ARM POSITION", 30, 50, (0, 0, 255), 0.75)
                draw_text(frame, "After physically checking, press R", 30, 85, (0, 0, 255), 0.6)

            elif state == "WAIT_ACK":
                draw_text(frame, "WAITING FOR POS ACK...", 30, 50, (0, 255, 255), 0.8)

            elif state == "WAIT":
                draw_text(frame, "ROBOT WORKING", 30, 50, (0, 255, 255), 0.9)
                draw_text(frame, "WAITING FOR DONE:CYCLE...", 30, height - 30, (0, 255, 255), 0.7)

            elif state == "SCAN":
                if control_mode != "AUTO":
                    state = "READY"
                    stable_count = 0
                    send_status = "AUTO MODE REQUIRED"
                elif ser is None or not link_confirmed:
                    state = "LINK_LOST"
                    stable_count = 0
                    send_status = "SERIAL NOT READY"
                elif result is None:
                    stable_count = 0
                    draw_text(frame, "SEARCHING RED OBJECT...", 30, 50, (0, 165, 255))
                else:
                    cx, cy = result["center"]
                    stable_count += 1
                    draw_text(
                        frame, f"STABLE: {stable_count}/{STABLE_FRAMES}",
                        30, 50, (0, 255, 0)
                    )

                    if stable_count >= STABLE_FRAMES:
                        base, arm, forearm = calculate_target_angles(
                            cx, cy, width, height
                        )
                        cmd = f"POS:{base:.1f},{arm:.1f},{forearm:.1f}"

                        log(
                            f"目标角度 BASE={base:.1f}, ARM={arm:.1f}, "
                            f"FOREARM={forearm:.1f}"
                        )
                        last_target_angles = (base, arm, forearm)

                        if send_cmd(ser, cmd):
                            state = "WAIT_ACK"
                            pos_sent_time = time.time()
                            send_status = "WAITING FOR OK:POS"
                            log("POS已写入串口，等待MCU返回 OK:POS")
                        else:
                            state = "LINK_LOST"
                            send_status = "SEND FAILED"
                            close_serial(ser)
                            ser = None
                            rx_buffer.clear()
                            link_confirmed = False
                            control_mode = "UNKNOWN"
                            log("位置发送失败，停止本轮视觉控制")

                        stable_count = 0

            # ---------- 目标角度显示 ----------
            if last_target_angles is not None:
                draw_target_info(frame, last_target_angles, send_status)

            # ---------- 状态和模式显示 ----------
            draw_text(frame, f"STATE: {state}", 30, height - 65, (255, 255, 255), 0.8)
            draw_text(frame, f"MODE: {control_mode}", 30, height - 100, (0, 255, 255), 0.8)

            if state == "READY":
                if ser is not None and link_confirmed and control_mode == "AUTO":
                    draw_text(frame, "PRESS SPACE TO DETECT", 30, height - 30, (0, 255, 0), 0.8)
                elif control_mode == "MANUAL":
                    draw_text(frame, "MANUAL MODE - USE JOYSTICKS", 30, height - 30, (0, 255, 255), 0.7)
                else:
                    draw_text(frame, "WAITING FOR MCU LINK / MODE", 30, height - 30, (0, 0, 255), 0.65)

            elif state == "SCAN":
                draw_text(frame, "DETECTING...", 30, height - 30, (0, 255, 255), 0.8)

            cv2.imshow("Robot Arm Vision", frame)
            key = cv2.waitKey(1) & 0xFF

            # ---------- 键盘控制 ----------
            if key == ord("q"):
                break

            # SPACE：开始识别
            elif key == 32:
                if state != "READY":
                    log(f"当前状态为 {state}，不能开始新的识别")
                elif ser is None or not link_confirmed:
                    log("串口通信尚未确认，不能开始视觉抓取")
                elif control_mode != "AUTO":
                    log("当前不是 AUTO 模式；请用 MCU 模式按键切换，并等待 MODE:AUTO")
                else:
                    state = "SCAN"
                    stable_count = 0
                    send_status = "DETECTING"
                    log("开始识别红色物体")

            # H：请求 HOME。MCU 当前协议没有 HOME 完成应答，因此发送后要求人工确认。
            elif key == ord("h"):
                if state != "READY":
                    log(f"当前状态为 {state}，不允许发送 HOME")
                elif ser is None or not link_confirmed:
                    log("串口未确认，HOME发送失败")
                elif control_mode != "AUTO":
                    log("当前不是 AUTO 模式，未发送 HOME")
                elif send_cmd(ser, "HOME"):
                    state = "NEEDS_CHECK"
                    send_status = "HOME SENT - CHECK POSITION"
                    log("HOME命令已发送。当前MCU协议没有HOME完成消息，请观察机械臂回位后按R确认")
                else:
                    state = "LINK_LOST"
                    send_status = "HOME SEND FAILED"

            # R：人工检查后复位软件状态，不发送任何运动命令
            elif key == ord("r"):
                if ser is None or not link_confirmed:
                    log("串口尚未恢复并完成 PING/PONG，不能复位")
                elif control_mode == "UNKNOWN":
                    log("尚未确认MCU模式。请拨动一次模式按键，收到 MODE:AUTO 或 MODE:MANUAL 后再按R")
                elif state in ("LINK_LOST", "NEEDS_CHECK"):
                    state = "READY"
                    stable_count = 0
                    send_status = "MANUAL CHECK CONFIRMED"
                    log("软件状态已复位。请确保机械臂已停止且位置安全，再开始下一轮")
                elif state == "SCAN":
                    state = "READY"
                    stable_count = 0
                    send_status = "SCAN RESET"
                    log("已取消本轮视觉识别")
                else:
                    log(f"当前状态为 {state}，无需复位")

    except KeyboardInterrupt:
        log("用户停止程序")
    except Exception as e:
        log(f"程序错误: {e}")
    finally:
        # 不自动发送 AUTO:0，避免中断 MCU 正在执行的状态机。
        close_serial(ser)
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        log("程序已退出")


if __name__ == "__main__":
    main()
