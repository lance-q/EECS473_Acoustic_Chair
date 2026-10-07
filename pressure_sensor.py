import serial
import csv
import time
from datetime import datetime
from collections import deque

import matplotlib.pyplot as plt
import matplotlib.animation as animation

PORT = "COM10"      # 改成你的 Arduino 端口
BAUD = 115200

WINDOW_SIZE = 500  # 显示最近500个点
ser = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(2)

filename = datetime.now().strftime("fsr_adc_%Y%m%d_%H%M%S.csv")
csv_file = open(filename, "w", newline="")
writer = csv.writer(csv_file)
writer.writerow(["pc_time", "adc"])

times = deque(maxlen=WINDOW_SIZE)
adcs = deque(maxlen=WINDOW_SIZE)

start_time = time.time()

fig, ax = plt.subplots()
line, = ax.plot([], [])

ax.set_title("FSR ADC Live Plot")
ax.set_xlabel("Time (s)")
ax.set_ylabel("ADC (14-bit)")

def update(frame):
    while ser.in_waiting:
        raw = ser.readline().decode(errors="ignore").strip()

        if not raw:
            continue

        try:
            adc = int(raw)
        except ValueError:
            continue

        now = time.time()
        t = now - start_time

        times.append(t)
        adcs.append(adc)

        writer.writerow([now, adc])

    if len(times) > 0:
        line.set_data(times, adcs)
        ax.set_xlim(max(0, times[0]), max(5, times[-1]))
        ax.relim()
        ax.autoscale_view(scalex=False, scaley=True)

    return line,

try:
    ani = animation.FuncAnimation(fig, update, interval=20)
    plt.show()

finally:
    csv_file.close()
    ser.close()
    print(f"Saved to {filename}")
