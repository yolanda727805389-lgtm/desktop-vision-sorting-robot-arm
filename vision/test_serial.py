
import serial
import time

ser = serial.Serial(
    "COM3",
    115200,
    timeout=0.2,
    write_timeout=1
)

time.sleep(2)
ser.reset_input_buffer()

cmd = b"PING\n"

print("开始发送")

for ch in cmd:
    ser.write(bytes([ch]))
    ser.flush()
    print("发送:", repr(bytes([ch])))
    time.sleep(0.03)

time.sleep(0.5)

data = ser.read(ser.in_waiting)

print("MCU 回复:", repr(data))

ser.close()
