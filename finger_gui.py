"""
واجهة التحكم في صباع الروبوت (Arduino Nano)
التشغيل:
    pip install pyserial opencv-python mediapipe pillow
    python finger_gui.py
"""
import math
import os
import threading
import time
import tkinter as tk
import urllib.request
from collections import deque
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

BAUD = 115200
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_landmarker.task")


class CameraTracker(threading.Thread):
    """يقرأ الكاميرا ويحسب مقدار تني السبابة في خيط منفصل."""

    def __init__(self, index):
        super().__init__(daemon=True)
        self.index = index
        self.running = True
        self.lock = threading.Lock()
        self.frame = None          # صورة RGB للعرض
        self.curl = None           # مجموع زوايا التني بالدرجات (None = مفيش إيد)
        self.status = "Starting camera..."
        self.error = None

    def stop(self):
        self.running = False

    def read(self):
        with self.lock:
            return self.frame, self.curl

    @staticmethod
    def bend(a, b, c):
        """زاوية الانحناء عند النقطة b (صفر = مفرود)."""
        v1 = (b.x - a.x, b.y - a.y, b.z - a.z)
        v2 = (c.x - b.x, c.y - b.y, c.z - b.z)
        n = math.hypot(*v1) * math.hypot(*v2)
        if n == 0:
            return 0.0
        cos = sum(i * j for i, j in zip(v1, v2)) / n
        return math.degrees(math.acos(max(-1.0, min(1.0, cos))))

    def run(self):
        cap = None
        detector = None
        try:
            import cv2
            import mediapipe as mp
            from mediapipe.tasks.python import BaseOptions, vision

            if not os.path.exists(MODEL_PATH):
                self.status = "Downloading hand model (first run only, needs internet)..."
                urllib.request.urlretrieve(MODEL_URL, MODEL_PATH + ".part")
                os.replace(MODEL_PATH + ".part", MODEL_PATH)

            # قراءة الموديل كـ bytes عشان المسارات العربي على ويندوز
            with open(MODEL_PATH, "rb") as f:
                model = f.read()
            detector = vision.HandLandmarker.create_from_options(
                vision.HandLandmarkerOptions(
                    base_options=BaseOptions(model_asset_buffer=model),
                    running_mode=vision.RunningMode.VIDEO,
                    num_hands=1))

            cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY)
            if not cap.isOpened():
                raise RuntimeError("Cannot open camera %d" % self.index)

            start = time.monotonic()
            last_ts = -1
            fails = 0
            while self.running:
                ok, frame = cap.read()
                if not ok:
                    fails += 1
                    if fails > 50:
                        raise RuntimeError("Camera stopped sending frames")
                    time.sleep(0.05)
                    continue
                fails = 0
                frame = cv2.flip(frame, 1)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                ts = max(int((time.monotonic() - start) * 1000), last_ts + 1)
                last_ts = ts
                result = detector.detect_for_video(
                    mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ts)

                curl = None
                if result.hand_landmarks:
                    w = result.hand_world_landmarks[0]
                    curl = (self.bend(w[0], w[5], w[6])
                            + self.bend(w[5], w[6], w[7])
                            + self.bend(w[6], w[7], w[8]))
                    h, wd = rgb.shape[:2]
                    lm = result.hand_landmarks[0]
                    pts = [(int(lm[i].x * wd), int(lm[i].y * h)) for i in (0, 5, 6, 7, 8)]
                    for p, q in zip(pts, pts[1:]):
                        cv2.line(rgb, p, q, (0, 230, 120), 3)
                    for p in pts:
                        cv2.circle(rgb, p, 6, (255, 80, 80), -1)

                with self.lock:
                    self.frame = cv2.resize(rgb, (400, 300))
                    self.curl = curl
                self.status = "Hand detected ✔" if curl is not None else "Show your hand to the camera"
        except Exception as e:
            self.error = str(e)
        finally:
            if cap is not None:
                cap.release()
            if detector is not None:
                detector.close()


class App:
    def __init__(self, root):
        self.root = root
        root.title("Robot Finger Control")
        root.resizable(False, False)

        self.ser = None
        self.rx = b""
        self.tracker = None
        self.configured = False
        self.last_rx = 0.0
        self.cam_percent = None
        self.curl_now = None
        self.history = deque(maxlen=200)
        self.photo = None

        self.mode = tk.IntVar(value=0)
        self.port = tk.StringVar()
        self.cam_index = tk.IntVar(value=0)
        self.min_angle = tk.IntVar(value=25)
        self.max_angle = tk.IntVar(value=140)
        self.reverse = tk.BooleanVar(value=False)
        self.curl_open = 15.0      # معايرة: صباع مفرود
        self.curl_closed = 200.0   # معايرة: صباع مقفول

        self.build_ui()
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    # ---------------- الواجهة ----------------
    def build_ui(self):
        pad = {"padx": 6, "pady": 4}

        top = ttk.LabelFrame(self.root, text="Connection")
        top.grid(row=0, column=0, columnspan=2, sticky="ew", **pad)
        ttk.Label(top, text="COM:").pack(side="left", **pad)
        self.port_box = ttk.Combobox(top, textvariable=self.port, width=38, state="readonly")
        self.port_box.pack(side="left", **pad)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left", **pad)
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side="left", **pad)
        self.conn_label = tk.Label(top, text="Disconnected", fg="#c0392b")
        self.conn_label.pack(side="left", **pad)

        src = ttk.LabelFrame(self.root, text="Control Source")
        src.grid(row=1, column=0, columnspan=2, sticky="ew", **pad)
        for text, value in (("Potentiometer", 0), ("Camera", 1)):
            tk.Radiobutton(src, text=text, value=value, variable=self.mode,
                           indicatoron=False, width=20, pady=6, selectcolor="#8fd19e",
                           command=self.change_mode).pack(side="left", **pad)
        ttk.Label(src, text="Camera index:").pack(side="left", **pad)
        ttk.Spinbox(src, from_=0, to=5, width=3, textvariable=self.cam_index).pack(side="left")

        cam = ttk.LabelFrame(self.root, text="Camera")
        cam.grid(row=2, column=0, sticky="nsew", **pad)
        holder = tk.Frame(cam, width=400, height=300, bg="#222")
        holder.pack(**pad)
        holder.pack_propagate(False)
        self.video = tk.Label(holder, bg="#222", fg="white", text="Camera is off")
        self.video.pack(expand=True, fill="both")
        self.cam_status = ttk.Label(cam, text="")
        self.cam_status.pack()
        cal = ttk.Frame(cam)
        cal.pack(**pad)
        ttk.Button(cal, text="Calibrate: Finger Open",
                   command=lambda: self.calibrate(True)).pack(side="left", padx=4)
        ttk.Button(cal, text="Calibrate: Finger Closed",
                   command=lambda: self.calibrate(False)).pack(side="left", padx=4)

        fb = ttk.LabelFrame(self.root, text="Feedback")
        fb.grid(row=2, column=1, sticky="nsew", **pad)
        self.values = {}
        rows = (("source", "Current source"), ("pot", "Potentiometer (0-1023)"),
                ("cam", "Your finger bend (camera)"), ("percent", "Bend percentage"),
                ("target", "Target angle"), ("current", "Servo angle"))
        for i, (key, label) in enumerate(rows):
            ttk.Label(fb, text=label).grid(row=i, column=1, sticky="e", **pad)
            var = tk.StringVar(value="—")
            ttk.Label(fb, textvariable=var, width=10, anchor="center",
                      font=("Consolas", 14, "bold")).grid(row=i, column=0, **pad)
            self.values[key] = var
        self.bar = ttk.Progressbar(fb, length=260, maximum=100)
        self.bar.grid(row=len(rows), column=0, columnspan=2, **pad)
        self.finger = tk.Canvas(fb, width=260, height=150, bg="white", highlightthickness=0)
        self.finger.grid(row=len(rows) + 1, column=0, columnspan=2, **pad)
        self.draw_finger(0)

        graph = ttk.LabelFrame(self.root, text="Motion Graph (gray: target, blue: servo)")
        graph.grid(row=3, column=0, columnspan=2, sticky="ew", **pad)
        self.graph = tk.Canvas(graph, width=700, height=100, bg="white", highlightthickness=0)
        self.graph.pack(**pad)

        cfg = ttk.LabelFrame(self.root, text="Servo Settings")
        cfg.grid(row=4, column=0, columnspan=2, sticky="ew", **pad)
        for label, var in (("Min angle", self.min_angle), ("Max angle", self.max_angle)):
            ttk.Label(cfg, text=label).pack(side="left", **pad)
            ttk.Spinbox(cfg, from_=0, to=180, increment=5, width=5,
                        textvariable=var).pack(side="left")
        ttk.Checkbutton(cfg, text="Reverse direction", variable=self.reverse).pack(side="left", **pad)
        ttk.Button(cfg, text="Apply", command=self.apply_settings).pack(side="left", **pad)

    def draw_finger(self, fraction):
        """رسمة صباع من 3 عقل بتتني حسب زاوية السيرفو."""
        c = self.finger
        c.delete("all")
        x, y, heading = 40, 45, 0.0
        c.create_rectangle(5, 25, 40, 65, fill="#555", outline="")
        for length, joint, width in ((60, 45, 22), (44, 75, 18), (32, 55, 14)):
            heading += math.radians(joint * fraction)
            nx, ny = x + length * math.cos(heading), y + length * math.sin(heading)
            c.create_line(x, y, nx, ny, width=width, capstyle="round", fill="#d9d4c7")
            c.create_oval(x - 4, y - 4, x + 4, y + 4, fill="#333")
            x, y = nx, ny

    def draw_graph(self):
        c = self.graph
        c.delete("all")
        for a in (0, 90, 180):
            y = 92 - a * 84 / 180
            c.create_line(30, y, 700, y, fill="#eee")
            c.create_text(15, y, text=str(a), fill="#888")
        if len(self.history) < 2:
            return
        for idx, color in ((0, "#aaaaaa"), (1, "#2471a3")):
            pts = []
            for i, item in enumerate(self.history):
                pts += [30 + i * 670 / (self.history.maxlen - 1), 92 - item[idx] * 84 / 180]
            c.create_line(*pts, fill=color, width=2)

    # ---------------- السيريال ----------------
    def refresh_ports(self):
        ports = ["%s - %s" % (p.device, p.description) for p in list_ports.comports()]
        self.port_box["values"] = ports
        if self.port.get() not in ports:
            self.port.set(ports[-1] if ports else "")

    def toggle_connection(self):
        if self.ser:
            self.disconnect()
            return
        if not self.port.get():
            messagebox.showwarning("COM", "Select a COM port first")
            return
        device = self.port.get().split(" - ")[0]
        try:
            self.ser = serial.Serial(device, BAUD, timeout=0, write_timeout=0.5)
        except (serial.SerialException, OSError) as e:
            messagebox.showerror("Connection failed",
                                 "%s\n\nClose the Arduino Serial Monitor and try again." % e)
            return
        self.rx = b""
        self.configured = False
        self.last_rx = time.monotonic()
        self.connect_btn.config(text="Disconnect")
        self.conn_label.config(text="Waiting for Arduino...", fg="#b9770e")

    def disconnect(self):
        if self.ser:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None
        self.configured = False
        self.connect_btn.config(text="Connect")
        self.conn_label.config(text="Disconnected", fg="#c0392b")
        for var in self.values.values():
            var.set("—")

    def send(self, cmd):
        if not (self.ser and self.configured):
            return
        try:
            self.ser.write((cmd + "\n").encode())
        except (serial.SerialException, OSError):
            self.disconnect()

    def read_serial(self):
        if not self.ser:
            return
        try:
            self.rx += self.ser.read(self.ser.in_waiting or 0)
        except (serial.SerialException, OSError):
            self.disconnect()
            return
        *lines, self.rx = self.rx.split(b"\n")
        for line in lines:
            parts = line.decode(errors="ignore").strip().split(",")
            if len(parts) != 6 or parts[0] != "F":
                continue
            try:
                mode, pot, percent, target, current = map(int, parts[1:])
            except ValueError:
                continue
            self.last_rx = time.monotonic()
            if not self.configured:
                # أول رد معناه إن الأردوينو خلص الريستارت وجاهز
                self.configured = True
                self.conn_label.config(text="Connected", fg="#1e8449")
                self.apply_settings()
                self.change_mode()
            self.values["source"].set("Camera" if mode else "Potentiometer")
            self.values["pot"].set(pot)
            self.values["percent"].set("%d %%" % percent)
            self.values["target"].set("%d°" % target)
            self.values["current"].set("%d°" % current)
            self.bar["value"] = percent
            self.history.append((target, current))
            lo, hi = self.min_angle_applied, self.max_angle_applied
            frac = min(1.0, max(0.0, (current - lo) / (hi - lo)))
            self.draw_finger(1 - frac if self.reverse_applied else frac)
        if self.ser and time.monotonic() - self.last_rx > 4:
            self.conn_label.config(text="No response - check COM port and sketch", fg="#c0392b")
        elif self.ser and self.configured:
            self.conn_label.config(text="Connected", fg="#1e8449")

    min_angle_applied = 20
    max_angle_applied = 160
    reverse_applied = False

    def apply_settings(self):
        try:
            lo, hi = self.min_angle.get(), self.max_angle.get()
        except tk.TclError:
            lo, hi = -1, -1
        if not 0 <= lo < hi <= 180:
            messagebox.showwarning("Angles", "Required: 0 ≤ min angle < max angle ≤ 180")
            return
        self.min_angle_applied, self.max_angle_applied = lo, hi
        self.reverse_applied = self.reverse.get()
        self.send("L%d,%d" % (lo, hi))
        self.send("R%d" % self.reverse_applied)

    # ---------------- الكاميرا ----------------
    def change_mode(self):
        if self.mode.get() == 1:
            if self.tracker is None or not self.tracker.is_alive():
                try:
                    index = self.cam_index.get()
                except tk.TclError:
                    index = 0
                self.cam_percent = None
                self.tracker = CameraTracker(index)
                self.tracker.start()
        else:
            self.stop_camera()
        self.send("M%d" % self.mode.get())

    def stop_camera(self):
        if self.tracker:
            self.tracker.stop()
            self.tracker.join(timeout=2)
            self.tracker = None
        self.cam_percent = None
        self.curl_now = None
        self.photo = None
        self.video.config(image="", text="Camera is off")
        self.cam_status.config(text="")
        self.values["cam"].set("—")

    def calibrate(self, is_open):
        if self.curl_now is None:
            messagebox.showinfo("Calibration", "Select Camera and show your hand first")
            return
        if is_open:
            self.curl_open = self.curl_now
        else:
            self.curl_closed = self.curl_now

    def update_camera(self):
        t = self.tracker
        if not t:
            return
        if t.error:
            error = t.error
            self.tracker = None
            self.mode.set(0)
            self.change_mode()
            messagebox.showerror("Camera", error)
            return
        frame, curl = t.read()
        self.cam_status.config(text=t.status)
        self.curl_now = curl
        if frame is not None:
            from PIL import Image, ImageTk
            self.photo = ImageTk.PhotoImage(Image.fromarray(frame))
            self.video.config(image=self.photo, text="")
        if curl is None:          # الإيد مش ظاهرة: الصباع يفضل مكانه
            return
        span = self.curl_closed - self.curl_open
        if abs(span) < 20:        # معايرة غلط
            self.cam_status.config(text="Bad calibration - calibrate open and closed again")
            return
        raw = min(100.0, max(0.0, (curl - self.curl_open) * 100 / span))
        prev = raw if self.cam_percent is None else self.cam_percent
        self.cam_percent = prev + 0.4 * (raw - prev)      # تنعيم
        self.values["cam"].set("%d %%" % round(self.cam_percent))
        self.send("P%d" % round(self.cam_percent))

    # ---------------- الحلقة الرئيسية ----------------
    def tick(self):
        self.read_serial()
        self.update_camera()
        self.draw_graph()
        self.root.after(40, self.tick)

    def close(self):
        self.stop_camera()
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
