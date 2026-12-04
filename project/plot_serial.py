#!/usr/bin/env python3
"""
Real-time plotter for the balancing / line-following robot.

  pip install pyserial pyqtgraph PyQt5
  python plot_serial.py COM7            (Windows)
  python plot_serial.py /dev/ttyACM0    (Linux)
  python plot_serial.py --list          (show available ports)

What it does
  - opens the port at 115200, sends 'c' so the robot switches to 50 Hz CSV mode
  - plots the last 10 s live, ~30 frames per second, 8 panels:
      gyro rate              | accelerometer X/Z (g)
      tilt: accel angle vs   | PID terms P, I, D and output
        filtered angle vs    |
        setpoint             |
      wheel PWM (each wheel) | drive: speed estimate and mode
      line sensors (6)       | line position and "found"
  - saves every sample of the run to logs/run_YYYYmmdd_HHMMSS.csv
  - prints all non-CSV lines from the robot (calibration, help) in this console
  - shows the real sample rate and any gaps (lost lines) in the window title
  - Space = pause/resume the plots (logging continues), close the window = stop
    (sends 't' so the robot goes back to readable text mode)

Close the serial monitor in VS Code first - only one program can own the port.
"""

import argparse
import collections
import csv
import os
import sys
import threading
import time

# CSV columns sent by the firmware (Print_CSV in main.c). Lines start with "$,".
COLUMNS = ["t_ms", "angle", "gyro", "acc", "out", "turn", "lean", "spd", "pos",
           "found", "mode", "D1", "D2", "D3", "D5", "D6", "D8", "bus_err", "scan_drop",
           "p", "i", "d", "pwm_r", "pwm_l", "ax", "az"]
SENSORS = ["D1", "D2", "D3", "D5", "D6", "D8"]
MODES = {0: "IDLE", 1: "FOLLOW", 2: "BRAKE", 3: "KICK"}
BLACK_THRESHOLD = 50       # LINE_BLACK_ON in main.c
WINDOW_S = 10.0            # seconds shown
MAX_POINTS = 2000          # ring buffer size (50 Hz * 40 s)
ACC_LSB_PER_G = 16384.0    # LSM303DLHC at +-2 g, 16-bit left-justified


def parse_line(line):
    """Return a dict for a valid CSV data line, otherwise None."""
    if not line.startswith("$,"):
        return None
    parts = line.strip().split(",")[1:]
    if len(parts) != len(COLUMNS):
        return None
    try:
        values = [float(p) for p in parts]
    except ValueError:
        return None
    return dict(zip(COLUMNS, values))


class SerialReader(threading.Thread):
    """Reads the port in the background so the plot never blocks the serial data."""

    def __init__(self, port, baud, log_path):
        super().__init__(daemon=True)
        import serial  # imported here so --help works without pyserial
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.lock = threading.Lock()
        self.data = {c: collections.deque(maxlen=MAX_POINTS) for c in COLUMNS}
        self.running = True
        self.samples = 0
        self.gaps = 0
        self.bad_lines = 0
        self._last_t = None
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_file = open(log_path, "w", newline="")
        self.log = csv.writer(self.log_file)
        self.log.writerow(["pc_time"] + COLUMNS)

    def send(self, text):
        try:
            self.ser.write(text.encode())
        except Exception:
            pass

    def run(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception as exc:
                print("Serial error:", exc)
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                row = parse_line(line)
                if row is None:
                    if line.startswith("$,"):
                        self.bad_lines += 1           # garbled data line
                    elif not line.startswith("#"):
                        print("robot>", line)          # calibration, help, text lines
                    continue
                if self._last_t is not None and row["t_ms"] - self._last_t > 45:
                    self.gaps += 1                      # expected spacing is 20 ms
                self._last_t = row["t_ms"]
                with self.lock:
                    for c in COLUMNS:
                        self.data[c].append(row[c])
                    self.samples += 1
                self.log.writerow([f"{time.time():.3f}"] + [row[c] for c in COLUMNS])

    def snapshot(self):
        with self.lock:
            return {c: list(v) for c, v in self.data.items()}

    def close(self):
        self.running = False
        self.send("t")
        time.sleep(0.2)
        try:
            self.ser.close()
        except Exception:
            pass
        self.log_file.close()


def list_ports():
    from serial.tools import list_ports as lp
    for p in lp.comports():
        print(f"{p.device:12s} {p.description}")


def main():
    ap = argparse.ArgumentParser(description="Live plot of the robot's UART CSV telemetry")
    ap.add_argument("port", nargs="?", help="serial port, e.g. COM7 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    if args.list:
        list_ports()
        return
    if not args.port:
        ap.error("give the serial port (use --list to see them)")

    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtWidgets

    log_path = os.path.join("logs", time.strftime("run_%Y%m%d_%H%M%S.csv"))
    reader = SerialReader(args.port, args.baud, log_path)
    reader.start()
    time.sleep(0.3)
    reader.send("c")                       # switch the robot to 50 Hz CSV mode
    print(f"Logging to {log_path}")

    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    win = pg.GraphicsLayoutWidget(title="Robot live data")
    win.resize(1500, 1000)

    def add_plot(row, col, title, ylabel):
        p = win.addPlot(row=row, col=col, title=title)
        p.showGrid(x=True, y=True, alpha=0.3)
        p.setLabel("left", ylabel)
        p.addLegend(offset=(10, 5))
        return p

    def pen(color, width=2, dash=False):
        return pg.mkPen(color, width=width, style=QtCore.Qt.DashLine if dash else QtCore.Qt.SolidLine)

    # row 0: raw IMU
    p_gyro = add_plot(0, 0, "Gyroscope (pitch rate)", "deg/s")
    c_gyro = p_gyro.plot(pen=pen("#4DD0E1"), name="gyro Y")
    p_accr = add_plot(0, 1, "Accelerometer (raw)", "g")
    c_ax = p_accr.plot(pen=pen("#F06292"), name="X")
    c_az = p_accr.plot(pen=pen("#AED581"), name="Z")

    # row 1: complementary filter and PID
    p_tilt = add_plot(1, 0, "Tilt angle: complementary filter", "deg")
    c_acc = p_tilt.plot(pen=pen("#90A4AE", 1), name="accel angle (noisy)")
    c_angle = p_tilt.plot(pen=pen("#4FC3F7", 2), name="filtered tilt")
    c_lean = p_tilt.plot(pen=pen("#FFB74D", 2, dash=True), name="setpoint")
    p_pid = add_plot(1, 1, "PID terms", "PWM units")
    c_p = p_pid.plot(pen=pen("#E57373"), name="P")
    c_i = p_pid.plot(pen=pen("#81C784"), name="I")
    c_d = p_pid.plot(pen=pen("#64B5F6"), name="D")
    c_out = p_pid.plot(pen=pen("w", 1, dash=True), name="output")

    # row 2: motors and drive
    p_pwm = add_plot(2, 0, "Wheel PWM (+ FORWARD, - BACKWARD)", "duty / 999")
    p_pwm.setYRange(-1000, 1000)
    c_pr = p_pwm.plot(pen=pen("#FF8A65"), name="right")
    c_pl = p_pwm.plot(pen=pen("#9575CD"), name="left")
    c_turn = p_pwm.plot(pen=pen("#FFF176", 1, dash=True), name="turn")
    p_drv = add_plot(2, 1, "Drive", "PWM units")
    c_spd = p_drv.plot(pen=pen("#81C784"), name="speed estimate")
    c_mode = p_drv.plot(pen=pen("#BDBDBD", 1), name="mode x50 (0 idle,1 follow,2 brake,3 kick)")

    # row 3: line
    p_sens = add_plot(3, 0, "Line sensors (minus white level)", "ADC counts")
    colors = ["#EF5350", "#FFA726", "#FFEE58", "#66BB6A", "#42A5F5", "#AB47BC"]
    c_sens = [p_sens.plot(pen=pen(col), name=n) for n, col in zip(SENSORS, colors)]
    p_sens.addItem(pg.InfiniteLine(pos=BLACK_THRESHOLD, angle=0,
                                   pen=pg.mkPen("w", style=QtCore.Qt.DotLine),
                                   label="black threshold", labelOpts={"position": 0.05}))
    p_line = add_plot(3, 1, "Line position", "sensor spacings")
    p_line.setYRange(-4, 4)
    c_pos = p_line.plot(pen=pen("#FFF176"), name="position (+ = D1 side)")
    c_found = p_line.plot(pen=pen("#90A4AE", 1), name="found (x3)")

    all_plots = (p_gyro, p_accr, p_tilt, p_pid, p_pwm, p_drv, p_sens, p_line)
    for p in all_plots[1:]:
        p.setXLink(p_gyro)
    p_sens.setLabel("bottom", "time", "s")
    p_line.setLabel("bottom", "time", "s")

    state = {"paused": False, "last_samples": 0, "last_time": time.time(), "rate": 0.0}

    def update():
        now = time.time()
        if now - state["last_time"] >= 1.0:
            state["rate"] = (reader.samples - state["last_samples"]) / (now - state["last_time"])
            if reader.samples == state["last_samples"]:
                reader.send("c")           # no CSV for 1 s (e.g. robot was reset): ask again
            state["last_samples"] = reader.samples
            state["last_time"] = now
        d = reader.snapshot()
        if not d["t_ms"]:
            win.setWindowTitle("Robot live data - waiting for CSV data (is the robot running?)")
            return
        mode = MODES.get(int(d["mode"][-1]), "?")
        win.setWindowTitle(
            f"Robot live data - {state['rate']:.0f} samples/s - gaps {reader.gaps} - "
            f"bad lines {reader.bad_lines} - mode {mode} - bus err {int(d['bus_err'][-1])} - "
            f"scan drops {int(d['scan_drop'][-1])}" + ("  [PAUSED]" if state["paused"] else ""))
        if state["paused"]:
            return
        t_end = d["t_ms"][-1]
        t = [(x - t_end) / 1000.0 for x in d["t_ms"]]
        c_gyro.setData(t, d["gyro"])
        c_ax.setData(t, [v / ACC_LSB_PER_G for v in d["ax"]])
        c_az.setData(t, [v / ACC_LSB_PER_G for v in d["az"]])
        c_acc.setData(t, d["acc"])
        c_angle.setData(t, d["angle"])
        c_lean.setData(t, d["lean"])
        c_p.setData(t, d["p"])
        c_i.setData(t, d["i"])
        c_d.setData(t, d["d"])
        c_out.setData(t, d["out"])
        c_pr.setData(t, d["pwm_r"])
        c_pl.setData(t, d["pwm_l"])
        c_turn.setData(t, d["turn"])
        c_spd.setData(t, d["spd"])
        c_mode.setData(t, [50 * m for m in d["mode"]])
        for curve, name in zip(c_sens, SENSORS):
            curve.setData(t, d[name])
        c_pos.setData(t, d["pos"])
        c_found.setData(t, [3 * f for f in d["found"]])
        p_gyro.setXRange(-WINDOW_S, 0, padding=0)

    def key_press(ev):
        if ev.key() == QtCore.Qt.Key_Space:
            state["paused"] = not state["paused"]

    win.keyPressEvent = key_press
    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(33)                        # ~30 frames per second

    win.show()
    try:
        app.exec_() if hasattr(app, "exec_") else app.exec()
    finally:
        reader.close()
        print(f"Saved {reader.samples} samples to {log_path}")


if __name__ == "__main__":
    main()