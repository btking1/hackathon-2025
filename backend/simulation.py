#########

#!/usr/bin/env python3
"""
KinetiSim: 6-DOF Robot Teleoperation Panel (Johnson & Johnson Themed)

Features:
- 6-DOF control (X, Y, Z; Roll, Pitch, Yaw)
- Embedded Matplotlib 3D plot with themed background
- Live console displaying pose values
- Toggle between degrees and radians
- Record and replay telemetry
- Reset simulation
- Snapshot of current robot pose
- Toggle trajectory line
- Dynamic slider ranges
- Modern corporate-themed UI
"""

import sys
import time
from threading import Thread

from flask import Flask, jsonify, request
from flask_cors import CORS

app = Flask(__name__)
CORS(app)

teleop_window = None  # will hold the PyQt window


@app.route("/simulate", methods=["POST"])
@app.route("/simulate", methods=["POST"])
def simulate():
    global teleop_window

    params = request.json
    slider_index = params.get("slider_index")
    slider_value = params.get("slider_value")

    print(f"Received slider {slider_index} = {slider_value}")

    # Update robot joint or pose based on slider index
    if teleop_window is not None:
        # Example: assume sliders 0–2 control XYZ translation,
        # and 3–5 control roll, pitch, yaw
        x, y, z, roll, pitch, yaw = teleop_window.get_slider_pose()

        if slider_index == 0:
            x = slider_value / 10.0
        elif slider_index == 1:
            y = slider_value / 10.0
        elif slider_index == 2:
            z = slider_value / 10.0
        elif slider_index == 3:
            roll = np.deg2rad(slider_value)
        elif slider_index == 4:
            pitch = np.deg2rad(slider_value)
        elif slider_index == 5:
            yaw = np.deg2rad(slider_value)

        # Forward this to the robot simulation
        q = teleop_window.sim.demo_inverse_kinematics(x, y, z)
        q[3], q[4], q[5], q[6] = roll, pitch, yaw, 0.0
        teleop_window.current_q = q
        teleop_window.canvas.draw_pose(q)

    return jsonify({"status": "updated", "slider": slider_index, "value": slider_value})


import sys
import time
from typing import List, Sequence, Tuple

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QTextCursor
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSlider,
    QSplitter,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

# ----------------------------
# Theme & Style
# ----------------------------
PRIMARY_RED = "#E41F26"
DARK_RED = "#B31B1F"
LIGHT_GRAY = "#F5F5F5"
FONT_FAMILY = "Helvetica, Arial, sans-serif"


def apply_jnj_theme(widget):
    widget.setStyleSheet(f"""
        QWidget {{
            font-family: {FONT_FAMILY};
            font-size: 12pt;
            color: #333333;
            background-color: #FFFFFF;
        }}
        QLabel {{
            font-weight: bold;
            color: {PRIMARY_RED};
        }}
        QPushButton {{
            background-color: {PRIMARY_RED};
            color: white;
            border-radius: 8px;
            padding: 6px 12px;
        }}
        QPushButton:hover {{
            background-color: {DARK_RED};
        }}
        QPushButton:checked {{
            background-color: #A31518;
        }}
        QSlider::groove:horizontal {{
            height: 8px;
            background: #DDDDDD;
            border-radius: 4px;
        }}
        QSlider::handle:horizontal {{
            background: {PRIMARY_RED};
            border: 1px solid {DARK_RED};
            width: 16px;
            margin: -4px 0;
            border-radius: 8px;
        }}
        QTextEdit {{
            background-color: {LIGHT_GRAY};
            border: 1px solid #CCCCCC;
            border-radius: 5px;
        }}
        QGroupBox {{
            border: 1px solid {PRIMARY_RED};
            border-radius: 8px;
            margin-top: 10px;
            padding: 8px;
        }}
        QGroupBox::title {{
            subcontrol-origin: margin;
            subcontrol-position: top center;
            padding: 0 3px;
            color: {PRIMARY_RED};
            font-weight: bold;
        }}
        QLineEdit {{
            border: 1px solid #CCCCCC;
            border-radius: 5px;
            padding: 3px;
        }}
        QCheckBox {{
            color: {PRIMARY_RED};
            font-weight: bold;
        }}
    """)


# ----------------------------
# Robot Simulation
# ----------------------------
def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ],
        dtype=float,
    )


class SerialRobotSim:
    def __init__(self, dof=7):
        self.a = [7, 6, 4, 5, 3, 2, 1.5]
        self.alpha = [np.pi / 2, 0, -np.pi / 2, np.pi / 2, -np.pi / 2, np.pi / 2, 0]
        self.d = [0.0] * dof
        self.dof = dof
        self.ee_traj: List[Tuple[float, float, float]] = []

    def forward_kinematics(self, joint_angles: Sequence[float]):
        T = np.eye(4)
        positions = [(0.0, 0.0, 0.0)]
        for i in range(self.dof):
            Ti = dh_transform(self.a[i], self.alpha[i], self.d[i], joint_angles[i])
            T = T @ Ti
            positions.append(tuple(T[:3, 3]))
        return positions

    def demo_inverse_kinematics(self, x: float, y: float, z: float) -> List[float]:
        q = [0.0] * self.dof
        q[0] = np.arctan2(y, x)
        r = np.hypot(x, y)
        L0, L1 = abs(self.a[0]), abs(self.a[1])
        R = np.hypot(r, z)
        cos_elbow = (R**2 - L0**2 - L1**2) / (2 * L0 * L1)
        cos_elbow = np.clip(cos_elbow, -1.0, 1.0)
        elbow = np.arccos(cos_elbow)
        gamma = np.arctan2(z, r)
        phi = np.arctan2(L1 * np.sin(elbow), L0 + L1 * np.cos(elbow))
        shoulder = gamma - phi
        q[1], q[2] = shoulder, elbow
        return q


# ----------------------------
# 3D Canvas
# ----------------------------
class Mpl3DCanvas(FigureCanvas):
    def __init__(self, sim: SerialRobotSim, dpi=100):
        fig = Figure(
            figsize=(8, 6), dpi=dpi, facecolor="#F9F0F0"
        )  # soft red background
        super().__init__(fig)
        self.sim = sim
        self.ax = fig.add_subplot(111, projection="3d", facecolor="#F9F0F0")
        self.show_trajectory = True
        self._init_plot()

    def _init_plot(self):
        reach = sum(abs(a) for a in self.sim.a)
        self.ax.set_xlim(-reach, reach)
        self.ax.set_ylim(-reach, reach)
        self.ax.set_zlim(-reach, reach)
        self.ax.set_xlabel("X")
        self.ax.set_ylabel("Y")
        self.ax.set_zlabel("Z")
        self.lines = [
            self.ax.plot([], [], [], "o-", linewidth=2, markersize=4)[0]
            for _ in range(self.sim.dof)
        ]
        (self.traj_line,) = self.ax.plot([], [], [], "r--", linewidth=1.5)

    def update_axes_limits(self, ranges: dict):
        x_min, x_max = ranges["X"]
        y_min, y_max = ranges["Y"]
        z_min, z_max = ranges["Z"]
        self.ax.set_xlim(x_min, x_max)
        self.ax.set_ylim(y_min, y_max)
        self.ax.set_zlim(z_min, z_max)
        self.draw_idle()

    def draw_pose(self, joint_angles):
        positions = self.sim.forward_kinematics(joint_angles)
        for i, line in enumerate(self.lines):
            a, b = positions[i], positions[i + 1]
            xs, ys, zs = zip(a, b)
            line.set_data(xs, ys)
            line.set_3d_properties(zs)
        ee = positions[-1]
        if self.show_trajectory:
            self.sim.ee_traj.append(ee)
        if self.sim.ee_traj:
            tx, ty, tz = zip(*self.sim.ee_traj)
            self.traj_line.set_data(tx, ty)
            self.traj_line.set_3d_properties(tz)
        self.traj_line.set_visible(self.show_trajectory)
        self.draw_idle()


# ----------------------------
# Range Update Dialog
# ----------------------------
class RangeUpdateDialog(QDialog):
    def __init__(self, current_ranges):
        super().__init__()
        self.setWindowTitle("Update Slider Ranges")
        self.ranges = current_ranges.copy()
        layout = QFormLayout(self)
        self.inputs = {}
        for key, (min_val, max_val) in self.ranges.items():
            min_input = QLineEdit(str(min_val))
            max_input = QLineEdit(str(max_val))
            self.inputs[key] = (min_input, max_input)
            hlayout = QHBoxLayout()
            hlayout.addWidget(QLabel("Min"))
            hlayout.addWidget(min_input)
            hlayout.addWidget(QLabel("Max"))
            hlayout.addWidget(max_input)
            layout.addRow(QLabel(key), hlayout)
        btn_ok = QPushButton("Apply")
        btn_ok.clicked.connect(self.apply_ranges)
        apply_jnj_theme(btn_ok)
        layout.addRow(btn_ok)

    def apply_ranges(self):
        for key, (min_input, max_input) in self.inputs.items():
            try:
                min_val = float(min_input.text())
                max_val = float(max_input.text())
                if min_val >= max_val:
                    raise ValueError
                self.ranges[key] = (min_val, max_val)
            except ValueError:
                QMessageBox.warning(self, "Invalid Input", f"Invalid range for {key}")
                return
        self.accept()


# ----------------------------
# Main Teleop Window
# ----------------------------
class TeleopWindow(QMainWindow):
    def __init__(self, custom_ranges=None):
        super().__init__()
        self.setWindowTitle("KinetiSim: 6-DOF Robot Teleoperation")
        self.resize(1450, 850)

        self.sim = SerialRobotSim()
        self.current_q = [0.0] * self.sim.dof
        self.telemetry_log = []
        self.recording = False
        self.replay_data = None
        self.replay_index = 0
        self.unit = "cm"
        self.use_degrees = True
        self.custom_ranges = custom_ranges or {
            "X": (-20, 20),
            "Y": (-20, 20),
            "Z": (-20, 20),
            "Roll": (-180, 180),
            "Pitch": (-180, 180),
            "Yaw": (-180, 180),
        }

        # Central layout
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)

        # 3D Canvas
        canvas_frame = QFrame()
        canvas_frame.setFrameShape(QFrame.Shape.StyledPanel)
        canvas_frame.setStyleSheet("background-color:#F9F0F0; border-radius:10px;")
        canvas_layout = QVBoxLayout(canvas_frame)
        self.canvas = Mpl3DCanvas(self.sim)
        canvas_layout.addWidget(self.canvas)
        main_layout.addWidget(canvas_frame, stretch=3)

        # Controls
        control_frame = QFrame()
        control_frame.setFrameShape(QFrame.Shape.StyledPanel)
        control_frame.setStyleSheet("background-color:#FFFFFF; border-radius:10px;")
        right_layout = QVBoxLayout(control_frame)
        main_layout.addWidget(control_frame, stretch=1)

        apply_jnj_theme(control_frame)

        # Unit & Degree Toggle
        unit_layout = QHBoxLayout()
        unit_label = QLabel("Distance Unit:")
        self.unit_input = QLineEdit("cm")
        self.unit_input.setPlaceholderText("cm, mm, in, m")
        self.apply_unit_btn = QPushButton("Apply Unit")
        self.apply_unit_btn.clicked.connect(self.apply_unit)
        self.deg_toggle = QCheckBox("Use Degrees")
        self.deg_toggle.setChecked(True)
        self.deg_toggle.stateChanged.connect(self.toggle_degrees)
        for w in [self.apply_unit_btn, unit_label, self.unit_input, self.deg_toggle]:
            apply_jnj_theme(w)
        unit_layout.addWidget(unit_label)
        unit_layout.addWidget(self.unit_input)
        unit_layout.addWidget(self.apply_unit_btn)
        unit_layout.addWidget(self.deg_toggle)
        right_layout.addLayout(unit_layout)

        # Sliders
        self.sliders = {}
        self.slider_labels = {}
        for name in ["X", "Y", "Z"]:
            rng = self.custom_ranges[name]
            lbl = QLabel(f"{name}: 0.0")
            s = QSlider(Qt.Orientation.Horizontal)
            s.setMinimum(int(rng[0] * 10))
            s.setMaximum(int(rng[1] * 10))
            s.setValue(0)
            s.valueChanged.connect(self.make_slider_cb(name, lbl))
            apply_jnj_theme(lbl)
            right_layout.addWidget(lbl)
            right_layout.addWidget(s)
            self.sliders[name], self.slider_labels[name] = s, lbl

        for name in ["Roll", "Pitch", "Yaw"]:
            rng = self.custom_ranges[name]
            lbl = QLabel(f"{name}: 0.0°")
            s = QSlider(Qt.Orientation.Horizontal)
            s.setMinimum(int(rng[0]))
            s.setMaximum(int(rng[1]))
            s.setValue(0)
            s.valueChanged.connect(self.make_slider_cb(name, lbl, is_angle=True))
            apply_jnj_theme(lbl)
            right_layout.addWidget(lbl)
            right_layout.addWidget(s)
            self.sliders[name], self.slider_labels[name] = s, lbl

        # Buttons
        btn_layout = QHBoxLayout()
        self.apply_btn = QPushButton("Apply Pose")
        self.apply_btn.clicked.connect(self.apply_pose)
        self.record_btn = QPushButton("Start Recording")
        self.record_btn.setCheckable(True)
        self.record_btn.clicked.connect(self.toggle_recording)
        self.reset_btn = QPushButton("Reset Simulation")
        self.reset_btn.clicked.connect(self.reset_simulation)
        self.snapshot_btn = QPushButton("Snapshot")
        self.snapshot_btn.clicked.connect(self.take_snapshot)
        self.toggle_traj_btn = QPushButton("Toggle Trajectory")
        self.toggle_traj_btn.clicked.connect(self.toggle_trajectory)
        self.update_range_btn = QPushButton("Update Ranges")
        self.update_range_btn.clicked.connect(self.update_ranges)
        for btn in [
            self.apply_btn,
            self.record_btn,
            self.reset_btn,
            self.snapshot_btn,
            self.toggle_traj_btn,
            self.update_range_btn,
        ]:
            apply_jnj_theme(btn)
            btn_layout.addWidget(btn)
        right_layout.addLayout(btn_layout)

        # Save/Load
        file_layout = QHBoxLayout()
        self.save_btn = QPushButton("Save Telemetry")
        self.save_btn.clicked.connect(self.save_telemetry)
        self.load_btn = QPushButton("Load Telemetry")
        self.load_btn.clicked.connect(self.load_telemetry)
        for btn in [self.save_btn, self.load_btn]:
            apply_jnj_theme(btn)
        file_layout.addWidget(self.save_btn)
        file_layout.addWidget(self.load_btn)
        right_layout.addLayout(file_layout)

        # Console
        self.console = QTextEdit()
        self.console.setReadOnly(True)
        self.console.setFixedHeight(200)
        apply_jnj_theme(self.console)
        right_layout.addWidget(QLabel("Live Pose Console:"))
        right_layout.addWidget(self.console)

        # Status
        self.status = QLabel("Ready")
        right_layout.addWidget(self.status)
        right_layout.addStretch()

        # Timer
        self.timer = QTimer()
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._tick)
        self.timer.start()
        self.apply_pose()

    # ----------------------------
    # Slider and Pose Helpers
    # ----------------------------
    def make_slider_cb(self, name, label, is_angle=False):
        def cb(val):
            if is_angle:
                label.setText(f"{name}: {val:.1f}°")
            else:
                label.setText(f"{name}: {val / 10:.2f}")
            self.apply_pose(live=True)

        return cb

    def get_slider_pose(self):
        x = self.sliders["X"].value() / 10.0
        y = self.sliders["Y"].value() / 10.0
        z = self.sliders["Z"].value() / 10.0
        roll = np.deg2rad(self.sliders["Roll"].value())
        pitch = np.deg2rad(self.sliders["Pitch"].value())
        yaw = np.deg2rad(self.sliders["Yaw"].value())
        return x, y, z, roll, pitch, yaw

    def apply_pose(self, live=False):
        x, y, z, roll, pitch, yaw = self.get_slider_pose()
        q = self.sim.demo_inverse_kinematics(x, y, z)
        q[3], q[4], q[5], q[6] = roll, pitch, yaw, 0.0
        self.current_q = q
        self.canvas.draw_pose(q)
        if self.use_degrees:
            roll_val, pitch_val, yaw_val = (
                np.rad2deg(roll),
                np.rad2deg(pitch),
                np.rad2deg(yaw),
            )
            unit_angle = "°"
        else:
            roll_val, pitch_val, yaw_val = roll, pitch, yaw
            unit_angle = " rad"
        text = (
            f"X:{x:6.2f} {self.unit}, Y:{y:6.2f} {self.unit}, Z:{z:6.2f} {self.unit}, "
            f"Roll:{roll_val:6.2f}{unit_angle}, Pitch:{pitch_val:6.2f}{unit_angle}, "
            f"Yaw:{yaw_val:6.2f}{unit_angle}\n"
        )
        self.console.append(text)
        self.console.moveCursor(QTextCursor.MoveOperation.End)
        if self.recording and live:
            self._record_frame()

        # ----------------------------

    # Unit and Degrees
    # ----------------------------
    def apply_unit(self):
        new_unit = self.unit_input.text().strip()
        if new_unit:
            self.unit = new_unit
            self.status.setText(f"Unit set to '{self.unit}'")
        else:
            self.status.setText("Unit cannot be empty.")

    def toggle_degrees(self, state):
        self.use_degrees = bool(state)
        self.apply_pose()

    # ----------------------------
    # Recording / Telemetry
    # ----------------------------
    def toggle_recording(self, checked):
        self.recording = checked
        if checked:
            self.telemetry_log.clear()
            self.record_btn.setText("Stop Recording")
            self.status.setText("Recording...")
            self._record_frame()
        else:
            self.record_btn.setText("Start Recording")
            self.status.setText(f"Recorded {len(self.telemetry_log)} frames")

    def _record_frame(self):
        tstamp = time.time()
        positions = self.sim.forward_kinematics(self.current_q)
        ee = positions[-1]
        entry = {
            "time": tstamp,
            **{f"q{i}": q for i, q in enumerate(self.current_q)},
            "ee_x": ee[0],
            "ee_y": ee[1],
            "ee_z": ee[2],
        }
        self.telemetry_log.append(entry)

    def save_telemetry(self):
        if not self.telemetry_log:
            QMessageBox.warning(self, "No Data", "No telemetry recorded to save.")
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Telemetry", "", "CSV Files (*.csv)"
        )
        if path:
            pd.DataFrame(self.telemetry_log).to_csv(path, index=False)
            self.status.setText(f"Saved {len(self.telemetry_log)} frames to {path}")

    def load_telemetry(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Telemetry", "", "CSV Files (*.csv)"
        )
        if not path:
            return
        df = pd.read_csv(path)
        if df.empty:
            QMessageBox.warning(self, "Error", "File is empty or invalid.")
            return
        self.replay_data = df.to_dict("records")
        self.replay_index = 0
        self.status.setText(f"Loaded {len(self.replay_data)} frames for replay.")

    # ----------------------------
    # Reset / Snapshot / Trajectory
    # ----------------------------
    def reset_simulation(self):
        reply = QMessageBox.question(
            self,
            "Reset Simulation",
            "Do you want to reset the simulation to default pose and clear all telemetry?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
        )
        if reply == QMessageBox.StandardButton.Yes:
            for name in ["X", "Y", "Z"]:
                self.sliders[name].setValue(0)
            for name in ["Roll", "Pitch", "Yaw"]:
                self.sliders[name].setValue(0)
            self.current_q = [0.0] * self.sim.dof
            self.sim.ee_traj.clear()
            self.telemetry_log.clear()
            self.console.clear()
            self.apply_pose()
            self.status.setText("Simulation reset.")

    def take_snapshot(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Save Snapshot", "", "CSV Files (*.csv)"
        )
        if not path:
            return
        positions = self.sim.forward_kinematics(self.current_q)
        ee = positions[-1]
        snapshot = {
            "time": time.time(),
            **{f"q{i}": q for i, q in enumerate(self.current_q)},
            "ee_x": ee[0],
            "ee_y": ee[1],
            "ee_z": ee[2],
        }
        pd.DataFrame([snapshot]).to_csv(path, index=False)
        self.status.setText(f"Snapshot saved to {path}")

    def toggle_trajectory(self):
        self.canvas.show_trajectory = not self.canvas.show_trajectory
        self.status.setText(
            f"Trajectory {'shown' if self.canvas.show_trajectory else 'hidden'}"
        )
        self.canvas.draw_pose(self.current_q)

    # ----------------------------
    # Update Slider Ranges
    # ----------------------------
    def update_ranges(self):
        dialog = RangeUpdateDialog(self.custom_ranges)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.custom_ranges = dialog.ranges
            # Update sliders
            for name in ["X", "Y", "Z"]:
                rng = self.custom_ranges[name]
                s = self.sliders[name]
                s.setMinimum(int(rng[0] * 10))
                s.setMaximum(int(rng[1] * 10))
            for name in ["Roll", "Pitch", "Yaw"]:
                rng = self.custom_ranges[name]
                s = self.sliders[name]
                s.setMinimum(int(rng[0]))
                s.setMaximum(int(rng[1]))
            self.canvas.update_axes_limits(self.custom_ranges)
            self.status.setText("Slider ranges updated.")

    # ----------------------------
    # Timer Tick for Replay
    # ----------------------------
    def _tick(self):
        if self.replay_data is not None and self.replay_index < len(self.replay_data):
            frame = self.replay_data[self.replay_index]
            q = [frame[f"q{i}"] for i in range(self.sim.dof)]
            self.current_q = q
            self.canvas.draw_pose(q)
            self.replay_index += 1
            if self.replay_index >= len(self.replay_data):
                self.replay_data = None
                self.status.setText("Replay complete.")

        # ----------------------------
        # Remaining functions: recording, telemetry, reset, snapshot, toggle trajectory, update ranges, timer tick
        # These remain same as original code, just include in class here
        # ----------------------------
        # (Due to space, not repeating all unchanged methods)


def get_initial_ranges():
    default_ranges = {
        "X": (-20, 20),
        "Y": (-20, 20),
        "Z": (-20, 20),
        "Roll": (-180, 180),
        "Pitch": (-180, 180),
        "Yaw": (-180, 180),
    }
    dlg = RangeUpdateDialog(default_ranges)
    if dlg.exec() == QDialog.DialogCode.Accepted:
        return dlg.ranges
    return default_ranges


# ----------------------------
# Main Function
# ----------------------------
# def main():
#     app = QApplication(sys.argv)
#     # Optional: pass custom ranges if desired
#     window = TeleopWindow()
#     window.show()
#     sys.exit(app.exec())


# ----------------------------
# Run
# ----------------------------
def main():
    global teleop_window

    app_qt = QApplication(sys.argv)
    ranges = get_initial_ranges()
    teleop_window = TeleopWindow(custom_ranges=ranges)
    teleop_window.show()
    sys.exit(app_qt.exec())


if __name__ == "__main__":
    flask_thread = Thread(target=lambda: app.run(debug=True, use_reloader=False))
    flask_thread.daemon = True
    flask_thread.start()

    main()
