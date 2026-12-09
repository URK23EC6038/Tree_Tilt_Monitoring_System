"""
Tree Tilt Monitoring System
Run: python tree_tilt_dashboard.py --port COM6
Install: py -m pip install -r requirements.txt
"""
import argparse, math, random, threading, time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

BG = "#071720"
PANEL = "#0d222d"
FG = "#e8f3f7"
MUTED = "#a8c4d1"
GREEN = "#36e58b"
RED = "#ff4c62"
BLUE = "#21a7ff"
YELLOW = "#ffc94a"

class TreeTiltDashboard:
    def __init__(self, root, port="COM6", demo=False):
        self.root = root
        self.root.title("Tree Tilt Monitoring System")
        self.root.geometry("1500x920")
        self.root.configure(bg=BG)
        self.port_name = port
        self.demo = demo
        self.ser = None
        self.running = True
        self.pitch = 0.0
        self.roll = 0.0
        self.ax = self.ay = 0
        self.az = 16384
        self.pir = 0
        self.history_pitch = deque([0.0]*30, maxlen=30)
        self.history_roll = deque([0.0]*30, maxlen=30)
        self.logs = deque(maxlen=8)
        self.last_update = "Waiting for data"
        self.connection = "DEMO MODE" if demo else "Connecting..."
        self._build_ui()
        if not demo:
            threading.Thread(target=self._serial_worker, daemon=True).start()
        self._refresh()

    def _build_ui(self):
        header = tk.Frame(self.root, bg="#102b38", padx=18, pady=12)
        header.pack(fill="x")
        tk.Label(header, text="🌿  Tree Tilt Monitoring System", bg="#102b38", fg=FG,
                 font=("Segoe UI", 22, "bold")).pack(side="left")
        tk.Label(header, text="Real-time 3D visualization • ESP8266 + MPU6050 + PIR",
                 bg="#102b38", fg="#8fd7ef", font=("Segoe UI", 11)).pack(side="left", padx=22)
        self.connection_label = tk.Label(header, text=self.connection, bg="#102b38", fg=GREEN,
                                          font=("Segoe UI", 11, "bold"))
        self.connection_label.pack(side="right", padx=10)

        body = tk.Frame(self.root, bg=BG, padx=12, pady=12)
        body.pack(fill="both", expand=True)
        left = tk.Frame(body, bg=BG, width=310)
        left.pack(side="left", fill="y", padx=(0, 10))
        center = tk.Frame(body, bg=BG)
        center.pack(side="left", fill="both", expand=True, padx=5)
        right = tk.Frame(body, bg=BG, width=330)
        right.pack(side="right", fill="y", padx=(10, 0))

        self._panel_title(left, "MPU6050 • ORIENTATION")
        self.angle_labels = {}
        for key, color in [("Pitch (X)", RED), ("Roll (Y)", BLUE)]:
            row = tk.Frame(left, bg=PANEL, padx=12, pady=8)
            row.pack(fill="x", pady=2)
            tk.Label(row, text=key, bg=PANEL, fg=color, font=("Segoe UI", 12, "bold")).pack(side="left")
            val = tk.Label(row, text="0.0°", bg=PANEL, fg=FG, font=("Segoe UI", 17, "bold"))
            val.pack(side="right")
            self.angle_labels[key] = val
        self.yaw_label = tk.Label(left, text="Yaw (Z): not estimated by accelerometer",
                                  bg=PANEL, fg=YELLOW, font=("Segoe UI", 10), padx=12, pady=8)
        self.yaw_label.pack(fill="x", pady=2)
        self._panel_title(left, "RAW ACCELEROMETER")
        self.raw_label = tk.Label(left, text="Accel X: 0\nAccel Y: 0\nAccel Z: 16384",
                                  justify="left", anchor="w", bg=PANEL, fg=MUTED,
                                  font=("Consolas", 11), padx=12, pady=12)
        self.raw_label.pack(fill="x", pady=(0, 10))
        self._panel_title(left, "PIR MOTION SENSOR")
        self.pir_label = tk.Label(left, text="NO MOTION", bg="#123a2c", fg=GREEN,
                                  font=("Segoe UI", 14, "bold"), padx=12, pady=16)
        self.pir_label.pack(fill="x", pady=(0, 10))
        self._panel_title(left, "SERIAL CONNECTION")
        self.port_label = tk.Label(left, text=f"Port: {self.port_name}\nBaud: 115200\nStatus: {self.connection}",
                                   bg=PANEL, fg=MUTED, justify="left", anchor="w",
                                   font=("Consolas", 10), padx=12, pady=12)
        self.port_label.pack(fill="x")
        if not self.demo:
            ports = [p.device for p in list_ports.comports()] if list_ports else []
            if ports:
                self.port_name = self.port_name if self.port_name in ports else ports[0]
            controls = tk.Frame(left, bg=BG, pady=8)
            controls.pack(fill="x")
            tk.Label(controls, text="COM port", bg=BG, fg=MUTED).pack(side="left")
            self.port_var = tk.StringVar(value=self.port_name)
            self.port_combo = ttk.Combobox(controls, textvariable=self.port_var, values=ports, width=12)
            self.port_combo.pack(side="left", padx=6)
            ttk.Button(controls, text="Reconnect", command=self._reconnect).pack(side="left")

        self.fig = Figure(figsize=(7.0, 6.3), dpi=100, facecolor=BG)
        self.ax3d = self.fig.add_subplot(111, projection="3d")
        self.canvas = FigureCanvasTkAgg(self.fig, master=center)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        tk.Label(center, text="Drag to rotate the 3D view • tree tilt follows pitch and roll",
                 bg=BG, fg=MUTED, font=("Segoe UI", 10)).pack(pady=5)

        self._panel_title(right, "TILT ANGLES")
        self.gauge_text = tk.Label(right, text="PITCH   0.0°\n\nROLL     0.0°",
                                   bg=PANEL, fg=FG, font=("Consolas", 16, "bold"),
                                   justify="left", padx=15, pady=18)
        self.gauge_text.pack(fill="x", pady=(0, 10))
        self._panel_title(right, "ANGLE HISTORY • 30 SAMPLES")
        self.fig2 = Figure(figsize=(3.2, 2.3), dpi=100, facecolor=PANEL)
        self.axline = self.fig2.add_subplot(111)
        self.axline.set_facecolor(PANEL)
        self.axline.tick_params(colors=MUTED, labelsize=8)
        for spine in self.axline.spines.values(): spine.set_color("#36515d")
        self.axline.grid(True, color="#29414d", linewidth=.5)
        self.line_pitch, = self.axline.plot([], [], color=RED, lw=2, label="Pitch")
        self.line_roll, = self.axline.plot([], [], color=BLUE, lw=2, label="Roll")
        self.axline.legend(facecolor=PANEL, labelcolor=FG, fontsize=8, loc="upper right")
        self.chart_canvas = FigureCanvasTkAgg(self.fig2, master=right)
        self.chart_canvas.get_tk_widget().pack(fill="x", pady=(0, 10))
        self._panel_title(right, "LIVE SENSOR LOG")
        self.log_label = tk.Label(right, text="Waiting for ESP8266 data…", bg=PANEL, fg=MUTED,
                                  justify="left", anchor="nw", font=("Consolas", 9),
                                  padx=8, pady=8, height=8)
        self.log_label.pack(fill="both", expand=True)

    def _panel_title(self, parent, title):
        tk.Label(parent, text=title, bg=BG, fg="#8fd7ef",
                 font=("Segoe UI", 10, "bold"), anchor="w", pady=6).pack(fill="x")

    def _serial_worker(self):
        while self.running:
            if self.ser is None:
                try:
                    if serial is None:
                        self.connection = "Install pyserial"
                        time.sleep(2)
                        continue
                    self.ser = serial.Serial(self.port_name, 115200, timeout=1)
                    self.connection = f"CONNECTED ({self.port_name})"
                except Exception as exc:
                    self.connection = f"DISCONNECTED: {exc}"
                    time.sleep(2)
                    continue
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("DATA,"):
                    parts = line.split(",")
                    if len(parts) >= 7:
                        self.pitch = float(parts[1]); self.roll = float(parts[2])
                        self.ax = int(parts[3]); self.ay = int(parts[4]); self.az = int(parts[5])
                        self.pir = int(parts[6])
                        self.history_pitch.append(self.pitch)
                        self.history_roll.append(self.roll)
                        self.last_update = time.strftime("%H:%M:%S")
                        self.logs.appendleft(f"{self.last_update}  {line}")
                elif line:
                    self.logs.appendleft(f"{time.strftime('%H:%M:%S')}  {line}")
            except Exception:
                try: self.ser.close()
                except Exception: pass
                self.ser = None

    def _reconnect(self):
        self.port_name = self.port_var.get().strip()
        if self.ser:
            try: self.ser.close()
            except Exception: pass
            self.ser = None
        self.connection = "Reconnecting..."

    def _draw_tree(self):
        a = self.ax3d
        a.clear()
        a.set_facecolor(BG)
        a.set_xlim(-2.2, 2.2); a.set_ylim(-2.2, 2.2); a.set_zlim(0, 5.2)
        a.set_box_aspect((1, 1, 1.25))
        a.set_xlabel("X", color=RED, labelpad=-2); a.set_ylabel("Y", color=BLUE, labelpad=-2)
        a.set_zlabel("Height (Z)", color=GREEN, labelpad=-2)
        a.tick_params(colors=MUTED, labelsize=7, pad=-2)
        for axis in [a.xaxis, a.yaxis, a.zaxis]:
            axis.pane.set_facecolor((0.03, 0.09, 0.12, 1))
            axis.pane.set_edgecolor("#36515d")
        a.grid(True, color="#29414d", linewidth=.5)
        # Map sensor angles to a tree lean; limit display tilt for clarity.
        pitch = math.radians(max(-45, min(45, self.pitch)))
        roll = math.radians(max(-45, min(45, self.roll)))
        def transform(x, y, z):
            # rotate about X and Y, with the trunk base anchored at z=0
            y1 = y*math.cos(roll) - z*math.sin(roll)
            z1 = y*math.sin(roll) + z*math.cos(roll)
            x2 = x*math.cos(pitch) + z1*math.sin(pitch)
            z2 = -x*math.sin(pitch) + z1*math.cos(pitch)
            return x2, y1, z2
        # trunk: tapered segmented cylinder
        for i in range(18):
            z0 = i*0.13; z1 = z0+0.14
            r0 = 0.18*(1-z0/3.0)+0.025
            r1 = 0.18*(1-z1/3.0)+0.02
            theta = np.linspace(0, 2*np.pi, 9)
            verts = []
            for th in theta:
                verts.append([r0*np.cos(th), r0*np.sin(th), z0])
            for th in theta:
                verts.append([r1*np.cos(th), r1*np.sin(th), z1])
            faces=[]
            for j in range(len(theta)-1):
                faces.append([verts[j], verts[j+1], verts[len(theta)+j+1], verts[len(theta)+j]])
            faces_t = [[transform(*p) for p in face] for face in faces]
            poly=Poly3DCollection(faces_t, facecolors="#795238", edgecolors="#4b3427", linewidths=.25, alpha=1)
            a.add_collection3d(poly)
        # Branches as brown lines
        rng = random.Random(13)
        for i in range(34):
            z = 0.65 + i*0.067
            ang = i*2.399
            length = (1.35*(1-z/3.25)**0.72)+0.08
            x0,y0,z0 = 0,0,z
            x1,y1,z1 = length*math.cos(ang), length*math.sin(ang), z+0.28
            p0=transform(x0,y0,z0); p1=transform(x1,y1,z1)
            a.plot([p0[0],p1[0]],[p0[1],p1[1]],[p0[2],p1[2]], color="#795238", lw=2.0, alpha=.9)
        # Dense leafy canopy, distributed in a natural tapered ellipsoid
        n=1700
        zs = np.array([rng.uniform(1.15, 4.5) for _ in range(n)])
        rs = 1.72 * (1 - (zs-1.15)/3.6)**0.82
        angles = np.array([rng.random()*2*np.pi for _ in range(n)])
        radii = np.sqrt(np.array([rng.random() for _ in range(n)]))*rs
        xs = radii*np.cos(angles); ys = radii*np.sin(angles)
        # green variation and small highlights
        greens = ["#1f6d37","#287d3d","#358b42","#4d9d4b","#19552d","#6aa84f"]
        cols = [greens[rng.randrange(len(greens))] for _ in range(n)]
        pts = np.array([transform(x,y,z) for x,y,z in zip(xs,ys,zs)])
        a.scatter(pts[:,0], pts[:,1], pts[:,2], c=cols, s=4, alpha=.82, depthshade=True, linewidths=0)
        # Base ground disk
        theta=np.linspace(0,2*np.pi,50)
        gx=.75*np.cos(theta); gy=.75*np.sin(theta); gz=np.zeros_like(theta)+.04
        gp=np.array([transform(x,y,z) for x,y,z in zip(gx,gy,gz)])
        a.plot(gp[:,0],gp[:,1],gp[:,2],color="#62a75c",lw=2)
        a.view_init(elev=18, azim=-58)
        a.set_title("LIVE 3D TREE ORIENTATION", color=FG, fontsize=12, pad=10, fontweight="bold")
        self.canvas.draw_idle()

    def _refresh(self):
        if not self.running: return
        if self.demo:
            self.pitch = 12.4*math.sin(time.time()*0.6)
            self.roll = 8.7*math.cos(time.time()*0.4)
            self.ax = int(2000*math.sin(time.time()))
            self.ay = int(1500*math.cos(time.time()))
            self.az = 15000 + int(500*math.sin(time.time()*.7))
            self.pir = 1 if int(time.time()) % 9 < 2 else 0
            self.history_pitch.append(self.pitch); self.history_roll.append(self.roll)
            self.logs.appendleft(f"{time.strftime('%H:%M:%S')}  DATA,{self.pitch:.2f},{self.roll:.2f},{self.ax},{self.ay},{self.az},{self.pir}")
            self.connection = "DEMO MODE • sample data"
        self.connection_label.config(text=self.connection,
                                     fg=GREEN if "CONNECTED" in self.connection or "DEMO" in self.connection else RED)
        self.angle_labels["Pitch (X)"].config(text=f"{self.pitch:.1f}°")
        self.angle_labels["Roll (Y)"].config(text=f"{self.roll:.1f}°")
        self.raw_label.config(text=f"Accel X: {self.ax}\nAccel Y: {self.ay}\nAccel Z: {self.az}")
        self.pir_label.config(text="MOTION DETECTED" if self.pir else "NO MOTION",
                              bg="#4a1720" if self.pir else "#123a2c",
                              fg=RED if self.pir else GREEN)
        self.port_label.config(text=f"Port: {self.port_name}\nBaud: 115200\nStatus: {self.connection}")
        self.gauge_text.config(text=f"PITCH   {self.pitch:>6.1f}°\n\nROLL     {self.roll:>6.1f}°")
        self.line_pitch.set_data(range(len(self.history_pitch)), list(self.history_pitch))
        self.line_roll.set_data(range(len(self.history_roll)), list(self.history_roll))
        self.axline.set_xlim(0, 29); self.axline.set_ylim(-60, 60)
        self.chart_canvas.draw_idle()
        self.log_label.config(text="\n".join(list(self.logs)[:8]) or "Waiting for ESP8266 data…")
        self._draw_tree()
        self.root.after(300, self._refresh)

    def close(self):
        self.running = False
        if self.ser:
            try: self.ser.close()
            except Exception: pass
        self.root.destroy()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM6", help="ESP8266 serial port, e.g. COM6")
    parser.add_argument("--demo", action="store_true", help="Run with simulated readings without hardware")
    args = parser.parse_args()
    root = tk.Tk()
    app = TreeTiltDashboard(root, args.port, args.demo)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()

if __name__ == "__main__":
    main()
