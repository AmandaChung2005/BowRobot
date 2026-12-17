import sys
import socket
import time
import numpy as np
import threading
from scipy.spatial.transform import Rotation
import math
import json
import subprocess
from pathlib import Path
import queue
import csv
from datetime import datetime, timezone

import config
import arm_control.arm_config as arm_config
import arm_control.calibration_data as cal
import arm_control.user_interface as user


# Initialization (Simulation vs Reality)
if config.simulation:
    sys.path.append(config.robodk_python_path)

    from robodk.robolink import Robolink, ITEM_TYPE_ROBOT
    from robodk.robomath import *

    RDK = Robolink()
    robot = RDK.Item(config.robotName, ITEM_TYPE_ROBOT)

    rtde_r = None
    
else:
    from rtde_receive import RTDEReceiveInterface

    rtde_r = RTDEReceiveInterface(config.host_ip, float(getattr(config, "rtde_freq", 500.0)))
    if config.simple:
        rtde_c = None
        rtde_io = None
    else: 
        from rtde_control import RTDEControlInterface
        from rtde_io import RTDEIOInterface
        rtde_c = RTDEControlInterface(config.host_ip)
        rtde_io = RTDEIOInterface(config.host_ip)
    robot = None
    force_offset = np.zeros(6)

def as_list(values):
    if hasattr(values, "tolist"):
        values = values.tolist()
    return [float(v) for v in values]

def format_vector(values):
    values = as_list(values)
    return "[" + ", ".join(f"{float(v):.8f}" for v in values) + "]"

def format_pose(values):
    return "p" + format_vector(as_list(values))

class LiveForcePlot:
    def __init__(self):
        viewer_path = (
            Path(__file__).resolve().parent.parent
            / "sensing"
            / "force_viewer.py"
        )

        if not viewer_path.exists():
            raise FileNotFoundError(
                f"Force Plot Viewer not found: {viewer_path}"
            )

        self.process = subprocess.Popen(
            [sys.executable, "-u", str(viewer_path)],
            stdin=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1
        )

        self.samples = queue.Queue()
        self.closed = False

        self.writer_thread = threading.Thread(
            target = self._write_samples,
            name = "force-plot-writer",
            daemon = True
        )
        self.writer_thread.start()

        print(
            f"Force Graph Viewer Launched: {viewer_path}",
            flush=True
        )

    def _write_samples(self):
        try:
            while True:
                message = self.samples.get()

                if message is None:
                    self.process.stdin.write(
                        json.dumps({"type": "finish"}) + "\n"
                    )
                    self.process.stdin.flush()
                    self.process.stdin.close()
                    return

                if self.process.poll() is not None:
                    return

                self.process.stdin.write(json.dumps(message) + "\n")
                self.process.stdin.flush()

        except (BrokenPipeError, OSError, ValueError) as exc:
            print(
                f"Force Viewer Stopped Receiving Samples: {exc}",
                flush=True
            )

    def sample(self, time_s, force_xyz, tcp_speed_m_s):
        if self.closed or self.process.poll() is not None:
            return

        force_xyz = np.asarray(force_xyz, dtype=float).flatten()
        tcp_speed_m_s = float(tcp_speed_m_s)

        if force_xyz.size < 3 or not np.all(np.isfinite(force_xyz[:3])) or not np.isfinite(tcp_speed_m_s):
            return

        if not np.all(np.isfinite(force_xyz[:3])):
            return

        if not np.isfinite(tcp_speed_m_s):
            return

        self.samples.put({
            "type": "sample",
            "time": float(time_s),
            "fx": float(force_xyz[0]),
            "fy": float(force_xyz[1]),
            "fz": float(force_xyz[2]),
            "tcp_speed_m_s": tcp_speed_m_s,
        })

    def finish(self):
        if self.closed:
            return

        self.closed = True
        self.samples.put(None)
        self.writer_thread.join(timeout=2.0)

# URScript Communication
def is_remote_control(timeout = 3.0):
    if config.simulation:
        return True

    dashboard_port = getattr(config, "dashboard_port", 29999)

    try:
        with socket.create_connection(
            (config.host_ip, dashboard_port),
            timeout=timeout
        ) as sock:
            sock.settimeout(timeout)

            # The Dashboard Server sends a greeting on connection.
            with sock.makefile(
                "r",
                encoding="utf-8",
                newline="\n"
            ) as dashboard:
                greeting = dashboard.readline().strip()

                if not greeting:
                    raise RuntimeError(
                        "Dashboard Server returned no greeting"
                    )

                # Ask the controller directly for Remote Control state.
                sock.sendall(b"is in remote control\n")
                response = dashboard.readline().strip().lower()

        if response == "true":
            return True

        if response == "false":
            return False

        raise RuntimeError(
            "Could not interpret Dashboard Server response to "
            f"'is in remote control': {response!r}"
        )

    except (OSError, TimeoutError) as exc:
        raise RuntimeError(
            "Could not query the Dashboard Server at "
            f"{config.host_ip}:{dashboard_port}. "
            "Check network connectivity and Dashboard Server access."
        ) from exc

script_counter = 0

def send_urscript(script, wait = 0.05):
    global script_counter

    script = script.strip()

    if not script:
        return

    lines = [
        line.strip()
        for line in script.strip().splitlines()
        if line.strip()
    ]
    
    starts_top_level = lines[0].strip().startswith(("def ", "thread "))

    if len(lines) > 1 and not starts_top_level:
        script_counter += 1

        function_name = f"urcmd_{script_counter}"

        body = "\n".join(
            " " + line
            for line in lines
        )

        script = (
            f"def {function_name}():\n"
            f"{body}\n"
            f"end\n"
            f"{function_name}()\n"
        )


    if not script.endswith("\n"):
        script += "\n"

    with socket.create_connection(
        (config.host_ip, config.script_port),
        timeout = 5.0
    ) as sock:
        sock.sendall(script.encode("utf-8"))

    time.sleep(wait)

def send_motion_script(
    script,
    register = 12,
    timeout = 30.0
):
    if config.simulation:
        send_urscript(script, wait = 0.0)
        return

    send_urscript(
        f"write_output_integer_register({register}, 0)",
        wait = 0.0
    )

    send_urscript(script, wait = 0.0)

    if not wait_script_complete(register, timeout):
        raise RuntimeError("Robot Motion Didn't Report Completion")

def wait_joints(target, tol = 0.01, timeout = 30.0):
    target = np.array(as_list(target), dtype = float)
    t0 = time.time()

    while time.time() - t0 < timeout:
        current = np.array(getCurrentJoints(), dtype = float)

        if np.linalg.norm(current - target) < tol:
            return True
        
        time.sleep(0.05)
    return False

def wait_pose(
        target,
        tol = 0.002,
        timeout = 30.0,
        task_frame = None,
        selection_vector = None
    ):
    target = np.array(as_list(target), dtype = float)
    t0 = time.time()

    if task_frame is not None and selection_vector is not None:
        R_task = Rotation.from_rotvec(
            np.asarray(task_frame[3:6],
            dtype = float)
        ).as_matrix()

        free_axes = np.array([bool(s) for s in selection_vector[:3]])

    else:
        R_task = np.eye(3)
        free_axes = np.zeros(3, dtype = bool)

    while time.time() - t0 < timeout:
        current = np.array(getActualTCPPose(), dtype = float)

        delta_base = current[:3] - target[:3]
        delta_task = R_task.T @ delta_base
        delta_task[free_axes] = 0.0

        if np.linalg.norm(delta_task) < tol:
            return True

        time.sleep(0.05)
    return False

def start_force_monitor(interval=None, show_graph=True):
    if config.simulation:
        print("Force Monitoring Unavailable in Simulation Mode")
        return None

    if interval is None:
        sample_rate_hz = float(
            getattr(config, "rtde_freq", 500.0)
        )
        if sample_rate_hz <= 0:
            raise ValueError("config.rtde_freq must be positive")
        sample_period = 1.0 / sample_rate_hz
    else:
        sample_period = float(interval)
        if sample_period <= 0:
            raise ValueError("interval must be positive")
        sample_rate_hz = 1.0 / sample_period

    stop_event = threading.Event()
    pause_event = threading.Event()
    live_plot = LiveForcePlot() if show_graph else None

    monitor_state = {
        "sample_count": 0,
        "start_time": None,
        "error": None
    }

    def monitor():
        start_time = time.monotonic()
        next_sample_time = start_time
        monitor_state["start_time"] = start_time

        try:
            while not stop_event.is_set():
                if pause_event.is_set():
                    stop_event.wait(0.01)
                    next_sample_time = time.monotonic()
                    continue

                tcp_pose = np.asarray(
                    rtde_r.getActualTCPPose(),
                    dtype = float
                ).flatten()

                raw_force = np.asarray(
                    rtde_r.getActualTCPForce(),
                    dtype = float
                ).flatten()

                tcp_speed = np.asarray(
                    rtde_r.getActualTCPSpeed(),
                    dtype = float
                ).flatten()

                if tcp_pose.size < 6 or raw_force.size < 3 or tcp_speed.size < 3:
                    raise RuntimeError(
                        "Could not read a valid TCP pose or force"
                    )

                offset = np.asarray(
                    get_force_offset(),
                    dtype=float
                ).flatten()

                corrected_force = raw_force[:3] - force_offset[:3]

                tcp_rotation = Rotation.from_rotvec(
                    tcp_pose[3:6]
                ).as_matrix()

                force_tcp = tcp_rotation.T @ corrected_force
                velocity_tcp = tcp_rotation.T @ tcp_speed[:3]
                tcp_speed_m_s = float(
                    np.linalg.norm(velocity_tcp)
                )

                elapsed = time.monotonic() - start_time

                if live_plot is not None:
                    live_plot.sample(
                        elapsed,
                        force_tcp,
                        tcp_speed_m_s
                    )
                    
                monitor_state["sample_count"] += 1

                next_sample_time += sample_period
                sleep_time = next_sample_time - time.monotonic()

                if sleep_time > 0:
                    stop_event.wait(sleep_time)
                else:
                    next_sample_time = time.monotonic()

        except Exception as exc:
            monitor_state["error"] = exc
            print(
                f"Force Monitor Stopped Due to Erro: {exc}"
            )

        finally:
            if live_plot is not None:
                live_plot.finish()

    thread = threading.Thread(
        target=monitor,
        name="force-monitor",
        daemon=True
    )
    thread.start()

    return {
        "thread": thread,
        "stop_event": stop_event,
        "pause_event": pause_event,
        "plot": live_plot,
        "state": monitor_state,
        "sample_rate_hz": sample_rate_hz
    }

force_monitor_console_pause_event = threading.Event()

def pause_force_monitor(force_monitor):
    if force_monitor is not None:
        force_monitor["pause_event"].set()

def pause_force_monitor_console_output():
    force_monitor_console_pause_event.set()

def resume_force_monitor(force_monitor):
    if force_monitor is not None:
        force_monitor["pause_event"].clear()

def resume_force_monitor_console_output():
    force_monitor_console_pause_event.clear()

def stop_force_monitor(force_monitor):
    if force_monitor is None:
        return
    
    force_monitor["stop_event"].set()
    force_monitor["thread"].join(timeout = 2.0)

    if force_monitor["thread"].is_alive():
        print(
            "Force Monitor Didn't Stop Within 2 Seconds",
            flush = True
        )
        return

    state = force_monitor["state"]
    start_time = state["start_time"]

    if start_time is not None:
        duration = max(time.monotonic() - start_time, 1e-9)
        actual_rate = state["sample_count"] / duration

        print(
            f"Force recording complete: "
            f"{state['sample_count']} samples, "
            f"{actual_rate:.1f} samples/s "
            f"(requested {force_monitor['sample_rate_hz']:.1f} Hz)",
            flush=True
        )
    
def zero_force_sensor():
    if config.simulation:
        return np.zeros(6)
    
    print("\nZeroing Force Sensor...")

    send_urscript("zero_ftsensor()", wait = 0.1)

    time.sleep(0.1)

    readings = []

    for _ in range(20):
        readings.append(
            np.asarray(
                rtde_r.getActualTCPForce(),
                dtype = float
            )
        )

        time.sleep(0.01)

    offset = np.mean(np.asarray(readings), axis = 0)

    return offset

def set_force_offset(offset):
    global force_offset

    force_offset = np.asarray(offset, dtype = float)

def get_force_offset():
    return force_offset.copy()


def start_force_csv_recorder(
    csv_path,
    metadata,
    sample_rate_hz=None,
    show_graph=True
):
    """
    Record force/torque, TCP linear velocity, and TCP pose to a CSV.

    Force, torque, and velocity are expressed in the current TCP frame.
    TCP pose is expressed in the robot base frame (m and rad).
    """
    if config.simulation:
        raise RuntimeError(
            "CSV force collection requires the real robot"
        )

    if sample_rate_hz is None:
        sample_rate_hz = float(
            getattr(config, "rtde_freq", 500.0)
        )

    sample_rate_hz = float(sample_rate_hz)

    if sample_rate_hz <= 0:
        raise ValueError("sample_rate_hz must be positive")

    sample_period = 1.0 / sample_rate_hz
    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    metadata = dict(metadata)

    stop_event = threading.Event()
    ready_event = threading.Event()

    live_plot = LiveForcePlot() if show_graph else None

    state = {
        "sample_count": 0,
        "start_monotonic": None,
        "error": None,
    }

    columns = [
        "sample_index",
        "elapsed_time_s",
        "Fx_tcp_N",
        "Fy_tcp_N",
        "Fz_tcp_N",
        "Mx_tcp_Nm",
        "My_tcp_Nm",
        "Mz_tcp_Nm",
        "Vx_tcp_m_s",
        "Vy_tcp_m_s",
        "Vz_tcp_m_s",
        "tcp_speed_magnitude_m_s",
        "tcp_x_base_m",
        "tcp_y_base_m",
        "tcp_z_base_m",
        "tcp_rx_base_rad",
        "tcp_ry_base_rad",
        "tcp_rz_base_rad"
    ]

    def record():
        try:
            with csv_path.open(
                "w",
                newline="",
                encoding="utf-8"
            ) as csv_file:
                metadata_writer = csv.writer(csv_file)
                metadata_writer.writerow(["# Trial metadata"])

                for key, value in metadata.items():
                    metadata_writer.writerow([f"# {key}", value])

                # Separate metadata from the per-sample table.
                metadata_writer.writerow([])
                metadata_writer.writerow(["# Per-sample measurements"])
                
                writer = csv.DictWriter(
                    csv_file,
                    fieldnames=columns
                )
                writer.writeheader()
                csv_file.flush()

                start_time = time.monotonic()
                state["start_monotonic"] = start_time
                ready_event.set()

                next_sample_time = start_time
                sample_index = 0

                while not stop_event.is_set():
                    # Read TCP pose, wrench, and linear/angular TCP speed.
                    tcp_pose = np.asarray(
                        rtde_r.getActualTCPPose(),
                        dtype=float
                    ).flatten()

                    raw_wrench = np.asarray(
                        rtde_r.getActualTCPForce(),
                        dtype=float
                    ).flatten()

                    tcp_speed = np.asarray(
                        rtde_r.getActualTCPSpeed(),
                        dtype=float
                    ).flatten()

                    if (
                        tcp_pose.size < 6
                        or raw_wrench.size < 6
                        or tcp_speed.size < 6
                    ):
                        raise RuntimeError(
                            "RTDE returned an incomplete TCP pose, "
                            "force, or speed sample"
                        )

                    # Subtract the sensor zero captured before the trial.
                    force_offset = np.asarray(
                        get_force_offset(),
                        dtype=float
                    ).flatten()

                    corrected_wrench_base = (
                        raw_wrench[:6] - force_offset[:6]
                    )

                    # Convert force, torque, and linear velocity to the
                    # current TCP coordinate frame.
                    tcp_rotation = Rotation.from_rotvec(
                        tcp_pose[3:6]
                    ).as_matrix()

                    force_tcp = (
                        tcp_rotation.T @ corrected_wrench_base[:3]
                    )

                    torque_tcp = (
                        tcp_rotation.T @ corrected_wrench_base[3:6]
                    )

                    velocity_tcp = (
                        tcp_rotation.T @ tcp_speed[:3]
                    )

                    elapsed_time = time.monotonic() - start_time

                    if live_plot is not None:
                        live_plot.sample(
                            elapsed_time,
                            force_tcp,
                            float(np.linalg.norm(velocity_tcp))
                        )

                    row = {
                        "sample_index": sample_index,
                        "elapsed_time_s": time.monotonic(),
                        "Fx_tcp_N": force_tcp[0],
                        "Fy_tcp_N": force_tcp[1],
                        "Fz_tcp_N": force_tcp[2],
                        "Mx_tcp_Nm": torque_tcp[0],
                        "My_tcp_Nm": torque_tcp[1],
                        "Mz_tcp_Nm": torque_tcp[2],
                        "Vx_tcp_m_s": velocity_tcp[0],
                        "Vy_tcp_m_s": velocity_tcp[1],
                        "Vz_tcp_m_s": velocity_tcp[2],
                        "tcp_speed_magnitude_m_s":
                            np.linalg.norm(velocity_tcp),
                        "tcp_x_base_m": tcp_pose[0],
                        "tcp_y_base_m": tcp_pose[1],
                        "tcp_z_base_m": tcp_pose[2],
                        "tcp_rx_base_rad": tcp_pose[3],
                        "tcp_ry_base_rad": tcp_pose[4],
                        "tcp_rz_base_rad": tcp_pose[5]
                    }

                    writer.writerow(row)
                    sample_index += 1
                    state["sample_count"] = sample_index

                    # Periodically flush data to disk.
                    if sample_index % 100 == 0:
                        csv_file.flush()

                    # Pace the polling loop at the requested sample rate.
                    next_sample_time += sample_period
                    remaining = next_sample_time - time.monotonic()

                    if remaining > 0:
                        stop_event.wait(remaining)
                    else:
                        # Don't busy-loop if the computer falls behind.
                        next_sample_time = time.monotonic()

                csv_file.flush()

        except Exception as exc:
            state["error"] = exc
            ready_event.set()
        finally:
            if live_plot is not None:
                live_plot.finish()

    thread = threading.Thread(
        target=record,
        name="force-csv-recorder",
        daemon=True
    )
    thread.start()

    if not ready_event.wait(timeout=5.0):
        stop_event.set()
        raise TimeoutError("Force CSV recorder did not start")

    if state["error"] is not None:
        stop_event.set()
        raise RuntimeError(
            f"Could not start CSV recording: {state['error']}"
        ) from state["error"]

    print(f"Recording this trial to: {csv_path}", flush=True)

    return {
        "path": csv_path,
        "thread": thread,
        "stop_event": stop_event,
        "state": state,
        "sample_rate_hz": sample_rate_hz,
    }


def stop_force_csv_recorder(recorder):
    """Stop a trial's CSV recording and report its achieved sample rate."""
    if recorder is None:
        return

    recorder["stop_event"].set()
    recorder["thread"].join(timeout=5.0)

    if recorder["thread"].is_alive():
        raise RuntimeError(
            "Force CSV recorder did not stop within 5 seconds"
        )

    state = recorder["state"]

    if state["error"] is not None:
        raise RuntimeError(
            f"Force CSV recording failed: {state['error']}"
        ) from state["error"]

    sample_count = state["sample_count"]
    start_time = state["start_monotonic"]

    if start_time is None:
        duration = 0.0
        average_rate = 0.0
    else:
        duration = max(time.monotonic() - start_time, 1e-9)
        average_rate = sample_count / duration

    print(
        f"Saved {sample_count} samples to {recorder['path']} "
        f"({average_rate:.1f} samples/s; "
        f"requested {recorder['sample_rate_hz']:.1f} Hz)",
        flush=True
    )

    return recorder["path"]

def run_data_collection_stroke(
    start_pose,
    end_pose,
    csv_path,
    metadata,
    target_velocity_m_s,
    acceleration_m_s2,
    lift_mm,
    neutral_dwell_s,
    approach_speed,
    approach_acceleration
):
    start_pose = np.asarray(
        as_list(start_pose),
        dtype=float
    ).flatten()

    end_pose = np.asarray(
        as_list(end_pose),
        dtype=float
    ).flatten()

    if start_pose.shape != (6,) or end_pose.shape != (6,):
        raise ValueError("Stroke poses must each contain 6 values")

    if not np.all(np.isfinite(start_pose)) or not np.all(
        np.isfinite(end_pose)
    ):
        raise ValueError("Stroke poses must be finite")

    target_velocity_m_s = float(target_velocity_m_s)
    acceleration_m_s2 = float(acceleration_m_s2)
    lift_mm = float(lift_mm)
    neutral_dwell_s = float(neutral_dwell_s)

    if target_velocity_m_s <= 0:
        raise ValueError("target_velocity_m_s must be positive")
    if acceleration_m_s2 <= 0:
        raise ValueError("acceleration_m_s2 must be positive")
    if lift_mm <= 0:
        raise ValueError("lift_mm must be positive")
    if neutral_dwell_s < 0:
        raise ValueError("neutral_dwell_s cannot be negative")

    # Validate that the stroke has enough travel to accelerate and
    # decelerate at the requested speed.
    stroke_distance_m = float(
        np.linalg.norm(end_pose[:3] - start_pose[:3]) / 1000.0
    )
    ramp_distance_m = (
        target_velocity_m_s ** 2 / acceleration_m_s2
    )

    if ramp_distance_m >= stroke_distance_m:
        raise ValueError(
            f"Stroke is {stroke_distance_m:.3f} m, but reaching "
            f"{target_velocity_m_s:.3f} m/s and decelerating at "
            f"{acceleration_m_s2:.3f} m/s^2 needs about "
            f"{ramp_distance_m:.3f} m. "
            "Reduce target speed, increase acceleration, or lengthen the stroke."
        )

    raised_start = start_pose.copy()
    raised_start[2] += lift_mm

    raised_end = end_pose.copy()
    raised_end[2] += lift_mm

    # Move at a raised height to above this stroke's start point.
    current_pose = current_pose_mm()
    travel_pose = raised_start.copy()
    travel_pose[2] = max(
        float(current_pose[2]),
        float(raised_start[2])
    )

    moveL(
        travel_pose.tolist(),
        approach_speed,
        approach_acceleration
    )

    # Lower to the raised start point if the transit height was higher.
    if abs(travel_pose[2] - raised_start[2]) > 0.5:
        moveL(
            raised_start.tolist(),
            approach_speed,
            approach_acceleration
        )

    # Zero force separately for this direction while the bow is lifted.
    force_offset = zero_force_sensor()
    set_force_offset(force_offset)

    # Lower onto the stroke start after zeroing.
    moveL(
        start_pose.tolist(),
        approach_speed,
        approach_acceleration
    )


    # Start a fresh CSV and graph for this directional stroke.
    recorder = start_force_csv_recorder(
        csv_path=csv_path,
        metadata=metadata,
        sample_rate_hz=float(
            getattr(config, "rtde_freq", 500.0)
        ),
        show_graph=True
    )

    try:
        # One blocking linear move: starts from rest, ramps to target speed,
        # cruises if there is enough stroke length, and stops at the endpoint.
        moveL(
            end_pose.tolist(),
            target_velocity_m_s,
            acceleration_m_s2
        )
    except Exception:
        try:
            stop()
        except Exception:
            pass
        raise
    finally:
        # Stop the CSV and finish this stroke's unsaved graph.
        stop_force_csv_recorder(recorder)

    moveL(
        raised_end.tolist(),
        approach_speed,
        approach_acceleration
    )

    # Let the acoustic/mechanical system settle while force recording is off.
    time.sleep(neutral_dwell_s)

    return raised_end.tolist()

# Motion control
def moveJ(joints, speed, acceleration):    
    print("\nMoving...")

    joints = as_list(joints)
    joints_rad = np.deg2rad(joints)
        
    if config.simulation:
        target_joints = np.asarray(
            joints,
            dtype=float
        )

        print("\nTarget Joints (deg):")
        print(
            np.round(
                target_joints,
                3
            )
        )

        # Convert degrees to radians for RoboDK FK
        target_joints_rad = np.deg2rad(
            target_joints
        )

        # RoboDK SolveFK expects a RoboDK Mat
        target_joints_mat = Mat(
            target_joints_rad.tolist()
        )

        tool_pose = robot.PoseTool()

        print("\nActive RoboDK Tool Pose:")
        print(tool_pose)

        # FK including the TCP/tool
        fk_pose = robot.SolveFK(
            target_joints_mat,
            tool_pose
        )

        fk_txyzrxyz = Pose_2_TxyzRxyz(
            fk_pose
        )

        print("\nFK TCP Pose From Target Joints:")
        print(
            np.round(
                fk_txyzrxyz,
                3
            )
        )

        print("\nStored Rosin Tip Calibration Pose:")
        print(
            np.round(
                arm_config.rosin_position["tip"],
                3
            )
        )

        print("\nMoving To Target Joints...")

        

        robot.setSpeed(
            speed_linear = arm_config.speed*1000,
            accel_linear = arm_config.acceleration*1000,
            speed_joints = np.degrees(speed),
            accel_joints = np.degrees(acceleration)
        )

        current = np.array(robot.Joints().list(), dtype = float)

        if np.linalg.norm(current - np.array(joints, dtype = float)) < 0.1:
            print("Already at Target Joint Position")
            return

        robot.MoveJ(target_joints.tolist(), blocking = True)

        actual_pose = Pose_2_TxyzRxyz(
            robot.Pose()
        )

        print("\nActual RoboDK Pose After MoveJ:")
        print(
            np.round(
                actual_pose,
                3
            )
        )

        return


    current = np.asarray(getCurrentJoints(), dtype = float)

    error = np.linalg.norm(current - joints_rad)

    if error < np.deg2rad(2.0):
        print("Already at Target Joint Position")
        return

    print("Sending moveJ...")

    send_urscript(
        f"movej("
        f"{format_vector(joints_rad)}, "
        f"a = {acceleration}, "
        f"v = {speed}"
        f")"
    )

    wait_joints(joints_rad)
    print("moveJ Complete")

def moveJ_safe(
        joints,
        speed,
        acceleration,
        target_pose,
        safety_distance = None
    ):
    print("\nChecking MoveJ Path...")

    joints = np.asarray(as_list(joints), dtype = float)

    target_pose = np.asarray(as_list(target_pose), dtype = float)

    if joints.shape != (6,):
        raise ValueError(
            f"moveJ_safe Expected 6 Joint Values, Got {joints}"
        )

    if target_pose.shape != (6,):
        raise ValueError(
            f"moveJ_safe Expected 6 Pose Values, Got {target_pose}"
        )

    if not config.avoidObstacles:
        print("\nObstacle Avoidance OFF")
        moveJ(joints.tolist(), speed, acceleration)
        return True

    start_pose = current_pose_mm()
    end_pose = collision_pose(target_pose)

    if not resolve_bow_path(
        start_pose,
        end_pose,
        target_pose,
        speed,
        acceleration,
        safety_distance = safety_distance
    ):
        return False

    moveJ(
       joints.tolist(),
       speed,
       acceleration
    )

    return True

def moveJ_blended(
    intermediate_joints,
    target_joints,
    speed,
    acceleration,
    blend_radius = 0.02
):
    intermediate_joints = np.asarray(
        as_list(intermediate_joints),
        dtype = float
    ).flatten()

    target_joints = np.asarray(
        as_list(target_joints),
        dtype = float
    ).flatten()

    if len(intermediate_joints) != 6:
        raise ValueError(
            "moveJ_blended intermediate_joints Must Contain 6 Values"
        )

    if len(target_joints) != 6:
        raise ValueError("moveJ_blended target_joints Must Contain 6 Values")
            
    if config.simulation:
        intermediate_joints_list = [float(joint) for joint in intermediate_joints]

        target_joints_list = [float(joint) for joint in target_joints]

        robot.setSpeed(
            speed_linear = speed * 1000,
            accel_linear = acceleration * 1000,
            speed_joints = np.degrees(speed),
            accel_joints = np.degrees(acceleration)
        )

        robot.MoveJ(intermediate_joints_list, blocking = False)

        user.wait_for_enter("diagnose")

        robot.MoveJ(target_joints_list, blocking = True)
        return

    intermediate_joints = np.deg2rad(
        np.asarray(
            as_list(intermediate_joints),
            dtype = float
        )
    )

    target_joints = np.deg2rad(
        np.asarray(
            as_list(target_joints),
            dtype = float
        )
    )

    script = f"""
def moveJ_blended():
    movej(
        {format_vector(intermediate_joints)},
        a = {acceleration},
        v = {speed},
        r = {blend_radius}
    )

    movej(
    {format_vector(target_joints)},
    a = {acceleration},
    v = {speed}
    )
end

moveJ_blended()
"""

    send_urscript(
        script,
        wait = 0.0
    )

    wait_joints(target_joints)

def moveL(pose, speed, acceleration):
    print("\nMoving...")
    pose = as_list(pose)

    if config.simulation:
        if isinstance(pose, list) and len(pose) == 16:
            rdk_pose = Mat([
                pose[0:4],
                pose[4:8],
                pose[8:12],
                pose[12:16]
            ])
        else:
            sim_pose = list(pose)
            sim_pose[3:6] = np.deg2rad(sim_pose[3:6]).tolist()
            rdk_pose = TxyzRxyz_2_Pose(sim_pose)


        robot.setSpeed(
            speed_linear = speed * 1000,
            accel_linear = acceleration * 1000
        )
        robot.MoveL(rdk_pose)
        return

    target_pose = np.array(pose, dtype = float)

    if target_pose.shape != (6,):
        raise ValueError(
            f"moveL Expected 6 Pose Values, Got {target_pose}: "
            f" shape = {target_pose.shape}"
        )

    current= np.asarray(getActualTCPPose(), dtype = float)

    position_error = np.linalg.norm(
        current[:3] - target_pose[:3] / 1000.0
    )

    target_rotation = Rotation.from_rotvec(
        np.deg2rad(target_pose[3:6])
    )

    current_rotation = Rotation.from_rotvec(
        current[3:6]
    )

    rotation_error = (
        current_rotation.inv() * target_rotation
    ).magnitude()

    if (
        position_error < 0.001
        and rotation_error < np.deg2rad(0.1)
    ):
        print("Already at Target Cartesian Position")
        return

    target_pose[:3] /= 1000.0
    target_pose[3:6] = np.deg2rad(
        target_pose[3:6]
    )

    send_urscript(
        f"movel("
        f"{format_pose(target_pose)}, "
        f"a = {acceleration}, "
        f"v = {speed}"
        f")"
    )

    wait_pose(target_pose)

    print("moveL Complete")

def moveL_safe(
        pose,
        speed,
        acceleration,
        safety_distance = None
):
    pose = np.asarray(as_list(pose), dtype = float)

    if pose.shape != (6,):
        raise ValueError("moveL_safe Expected 6 Pose Values")

    if not config.avoidObstacles:
        print("\nObstacle Avoidance OFF")
        moveL(pose.tolist(), speed, acceleration)
        return True

    start_pose = current_pose_mm()
    end_pose = collision_pose(pose)

    if not resolve_bow_path(
        start_pose,
        end_pose,
        pose,
        speed,
        acceleration,
        safety_distance = safety_distance
    ):
        print("\nUnable to Navigate Around Obstacle - Not Moving")
        return False

    print("Path Clear")

    moveL(
        pose.tolist(),
        speed,
        acceleration
    )

    return True

def moveL_blended(
    intermediate_pose,
    target_pose,
    speed,
    acceleration,
    blend_radius = 0.02
):
    intermediate_pose = np.asarray(
        as_list(intermediate_pose),
        dtype = float
    )
    
    target_pose = np.asarray(
        as_list(target_pose),
        dtype = float
    ).copy()

    if intermediate_pose.shape != (6,):
        raise ValueError("moveL_blended intermediate_pose Must Contain 6 Values")

    if target_pose.shape != (6,):
        raise ValueError("moveL_blended target_pose Must Contain 6 Values")
    

    intermediate_pose[:3] /= 1000.0
    intermediate_pose[3:6] = np.deg2rad(intermediate_pose[3:6])

    target_pose[:3] /= 1000.0
    target_pose[3:6] = np.deg2rad(target_pose[3:6])

    script = f"""
def moveL_blended():
    movel(
        {format_pose(intermediate_pose)},
        a = {acceleration},
        v = {speed},
        r = {blend_radius}
    )

    movel(
        {format_pose(target_pose)},
        a = {acceleration},
        v = {speed}
    )

end

moveL_blended()
"""

    send_urscript(script, wait = 0.0)

    wait_pose(target_pose)

def servoJ(
        joints,
        acceleration,
        speed,
        dt,
        lookahead_time,
        gain
    ):
    print("\nMoving...")

    joints = np.asarray(as_list(joints), dtype = float)

    if joints.shape != (6,):
        raise ValueError(
            f"servoJ Expected 6 Joint Values, Got {joints}"
        )

    if config.simulation:
        robot.setJoints(joints.tolist())
        return

    send_urscript(
        f"servoj("
        f"{format_vector(joints)}, "
        f"a = {acceleration}, "
        f"v = {speed}, "
        f"t = {dt}, "
        f"lookahead_time = {lookahead_time}, "
        f"gain = {gain}"
        f")",
        wait = 0.0
    )

def servoJ_trajectory(
    joint,
    amplitude_deg,
    half_duration,
    dt = 0.002,
    lookahead_time = 0.1,
    gain = 300
):
    if config.simulation:
        raise RuntimeError(
            "servoJ_trajectory is Only Implemented on the Real Robot"
        )

    if joint not in range(6):
        raise ValueError("Joint Must Be Between 0 and 5")

    if amplitude_deg == 0:
        raise ValueError("amplitude_deg Can't Be 0")

    if half_duration <= 0:
        raise ValueError("half_duration Must Be Positive")

    amplitude = np.deg2rad(amplitude_deg)
    half_steps = max(
        1,
        round(half_duration / dt)
    )

    def target_expression(offset):
        values = [
            f"q_start[{i}]"
            for i in range(6)
        ]

        values[joint] = (
            f"q_start[{joint}] + ({offset})"
        )

        return("[" + ", ".join(values) + "]")

    outbound = target_expression(
        f"{amplitude:.10f} * blend"
    )

    inbound = target_expression(
        f"{amplitude:.10f} * (1.0 - blend)"
    )

    start = target_expression("0.0")
    script = f"""
        def servoj_trajectory():
            q_start = get_actual_joint_positions()
            
            i = 0
            while i <= {half_steps}:
                u = i / {float(half_steps):.1f}
                blend = 10.0*u*u*u - 15.0*u*u*u*u + 6.0*u*u*u*u*u

                servoj(
                    {outbound},
                    t = {dt:.4f},
                    lookahead_time = {lookahead_time:.3f},
                    gain = {gain}
                )

                i = i + 1
            end

            i = 0
            while i <= {half_steps}:
                u = i / {float(half_steps):.1f}
                blend = 10.0*u*u*u - 15.0*u*u*u*u + 6.0*u*u*u*u*u

                servoj(
                    {inbound},
                    t = {dt:.4f},
                    lookahead_time = {lookahead_time:.3f},
                    gain = {gain}
                )

                i = i + 1
            end

            i = 0
            while i < 125:
                servoj(
                    {start},
                    t = {dt:.4f},
                    lookahead_time = {lookahead_time:.3f},
                    gain = {gain}
                )

                i = i + 1
            end

            servoj_trajectory()
    """

    send_urscript(
        script,
        wait = 0.0
    )

# Cartesian Jogging
last_motion = None

def jogCartesian(selection_vector, wrench):
    global last_motion

    if config.simulation:
        pose = robot.Pose()

        dx = dy = dz = 0.0
        rx = ry = rz = 0.0

        motion = ""

        if selection_vector[0]:
            dx = np.sign(wrench[0]) * arm_config.step_xyz
            motion += "+X " if dx >0 else "-X "
        if selection_vector[1]:
            dy = np.sign(wrench[1]) * arm_config.step_xyz
            motion += "+Y " if dy >0 else "-Y "
        if selection_vector[2]:
            dz =  np.sign(wrench[2]) * arm_config.step_xyz
            motion += "+Z " if dz >0 else "-Z "
        if selection_vector[3]:
            rx = np.sign(wrench[3]) * arm_config.step_rot
            motion += "+Roll " if rx >0 else "-Roll "
        if selection_vector[4]:
            ry = np.sign(wrench[4]) * arm_config.step_rot
            motion += "+Pitch " if ry >0 else "-Pitch "
        if selection_vector[5]:
            rz = np.sign(wrench[5]) * arm_config.step_rot
            motion += "+Yaw " if rz >0 else "-Yaw "
        
        motion = motion.strip()

        if motion != last_motion:
            print(motion)
            last_motion = motion

        pose = pose * transl(dx, dy, dz)
        pose = pose * rotx(rx)
        pose = pose * roty(ry)
        pose = pose * rotz(rz)

        robot.MoveL(pose)
        return
    
    pose = np.asarray(getActualTCPPose(), dtype = float).copy()

    vx = vy = vz = 0.0
    rx = ry = rz = 0.0

    motion = ""

    speed_xyz = arm_config.speed
    speed_rot = arm_config.joint_speed

    if selection_vector[0]:
        vx = np.sign(wrench[0]) * speed_xyz
        motion += "+X" if vx > 0 else "-X"
    if selection_vector[1]:
        vy = np.sign(wrench[1]) * speed_xyz
        motion += "+Y" if vy > 0 else "-Y"
    if selection_vector[2]:
        vz = np.sign(wrench[2]) * speed_xyz
        motion += "+Z" if vz > 0 else "-Z"
    if selection_vector[3]:
        rx = np.sign(wrench[3]) * speed_rot
        motion += "+Roll" if rx > 0 else "-Roll"
    if selection_vector[4]:
        ry = np.sign(wrench[4]) * speed_rot
        motion += "+Pitch" if ry > 0 else "-Pitch"
    if selection_vector[5]:
        rz = np.sign(wrench[5]) * speed_rot
        motion += "+Yaw" if rz > 0 else "-Yaw"

    motion = motion.strip()

    if motion != last_motion:
        print(f"Moving in {motion}")
        last_motion = motion

    send_urscript(
        f"speedl("
        f"[{vx}, {vy}, {vz}, {rx}, {ry}, {rz}], "
        f"{arm_config.acceleration}, "
        f"0.1"
        f")",
        wait = 0.0
    )

    return

def execute_bowing_path(
    cartesian_path,
    joint_path,
    cycles = 1,
    rosin = False,
    commanded_force = None,
    position_tolerance_mm = 2.0
):
    cartesian_path = [
        np.asarray(as_list(pose), dtype = float).flatten()
        for pose in cartesian_path
    ]
    joint_path = [
        np.asarray(as_list(joints), dtype = float).flatten()
        for joints in joint_path
    ]

    if len(cartesian_path) < 2:
        raise ValueError("cartesian_path Must Have At Least 2 Poses")
    if len(cartesian_path) != len(joint_path):
        raise ValueError("cartesian_path and joint_path Must Have the Same Length")

    if cycles <= 0:
        raise ValueError("cycles Must Be Positive")
    for index, pose in enumerate(cartesian_path):
        if pose.shape != (6,):
            raise ValueError(
                f"Cartesian Pose {index} Must Contain 6 Values"
            )
        if not np.all(np.isfinite(pose)):
            raise ValueError(
                f"Cartesian Pose {index} Contains Non-Finite Values"
            )
    for index, joints in enumerate(joint_path):
        if joints.shape != (6,):
            raise ValueError(
                f"Joint Target {index} Must Contain 6 Values"
            )

    if config.simulation or not arm_config.useForce:
        task_frame = None

        if not config.simulation:
            task_frame = generate_task_frame()

        for cycle in range(cycles):
            print(f"\nBowing Cycle {cycle + 1} / {cycles}")

            for index in range(len(cartesian_path) - 1):
                user.check_halt()

                bowing_segment(
                    cartesian_path[index],
                    cartesian_path[index + 1],
                    joint_path[index],
                    joint_path[index + 1],
                    rosin = rosin,
                    task_frame = task_frame
                )
        return

    if commanded_force is None:
        if rosin:
            commanded_force = abs(
                float(arm_config.rosin_wrench[2])
            )
        else:
            commanded_force = arm_config.bow_force

    pid_settings = dict(
        getattr(arm_config, "manual_force_pid", {})
    )

    command_lock = threading.Lock()
    target_reached = threading.Event()

    bow_state = {
        "target_mm": None,
        "axis_base": None,
        "initial_remaining_m": None,
    }

    worker_state = {
        "error": None
    }

    max_bow_speed = abs(float(arm_config.bow_speed))
    bow_acceleration = abs(float(arm_config.bow_acceleration))
    position_tolerance_m = position_tolerance_mm / 1000.0

    if max_bow_speed <= 0:
        raise ValueError("arm_config.bow_speed Must Be Positive")

    if bow_acceleration <= 0:
        raise ValueError("arm_conifg.bow_acceleration Must Be Positive")

    def bow_velocity_tcp():
        with command_lock:
            target_mm = bow_state["target_mm"]
            axis_base = bow_state["axis_base"]
            initial_remaining_m = bow_state["initial_remaining_m"]

        if target_mm is None or axis_base is None:
            return 0.0

        current_pose = np.asarray(
            getActualTCPPose(), 
            dtype = float
        ).flatten()

        if current_pose.size < 6:
            raise RuntimeError(
                "Couldn't Read a Valid TCP Pose During Bowing"
            )
        target_position_m = np.asarray(
            target_mm,
            dtype = float
        ) / 1000.0

        remaining_vecotr = target_position_m - current_pose[:3]

        remaining_m = float(np.dot(
            remaining_vecotr,
            axis_base
        ))

        crossed_target = (
            initial_remaining_m is not None
            and remaining_m * initial_remaining_m <= 0.0
        )

        if abs(remaining_m) <= position_tolerance_m or crossed_target:
            target_reached.set()
            return 0.0

        current_rotation = Rotation.from_rotvec(
            current_pose[3:6]
        ).as_matrix()

        current_tcp_x_base = current_rotation[:, 0]

        axis_alignment = float(np.dot(
            current_tcp_x_base,
            axis_base
        ))

        if abs(axis_alignment) < 0.5:
            raise RuntimeError(
                "TCP-local X Orientation Changed Too Much During Stroked. Refusing to Continue."
            )

        requested_speed = math.sqrt(
            2.0 * bow_acceleration * abs(remaining_m)
        )

        requested_speed = min(
            max_bow_speed,
            requested_speed
        )

        local_x_sign = (
            1.0 if remaining_m * axis_alignment > 0.0 else -1.0
        )

        return local_x_sign * requested_speed
    
    def force_worker():
        try:
            forceModeManual(
                commanded_force = commanded_force,
                bow_velocity_tcp = bow_velocity_tcp,
                **pid_settings
            )
        except BaseException as exc:
            worker_state["error"] = exc

    force_thread = threading.Thread(
        target = force_worker,
        name = "bowing-pid-force-controller",
        daemon = True
    )

    def check_force_worker():
        if worker_state["error"] is not None:
            raise RuntimeError(
                "PID force-control Worker Failed"
            ) from worker_state["error"]

        if not force_thread.is_alive():
            raise RuntimeError(
                "PID force-control Worker Stopped Unexpectedly"
            )

    print(
        f"\nStarting BOwing Path at "
        f"{commanded_force:.3f} N"
    )

    force_thread.start()

    try:
        time.sleep(0.1)
        check_force_worker()

        for cycle in range(cycles):
            print(f"\nBowing Cycle {cycle + 1} / {cycles}")

            for index in range(1, len(cartesian_path)):
                user.check_halt()
                check_force_worker()
                target_pose = cartesian_path[index]
                target_position_mm = target_pose[:3].copy()

                current_pose = np.asarray(
                    getActualTCPPose(),
                    dtype = float
                ).flatten()

                current_rotation = Rotation.from_rotvec(
                    current_pose[3:6]
                ).as_matrix()

                stroke_axis_base = current_rotation[:, 0]

                target_delta_m = (
                    target_position_mm / 1000.0 - current_pose[:3]
                )

                initial_remaining_m = float(np.dot(
                    target_delta_m,
                    stroke_axis_base
                ))

                if abs(initial_remaining_m) <= position_tolerance_m:
                    print(
                        f"Segment {index}: Already at Target Along TCP-local X"
                    )
                    continue

                cross_track_m = (
                    target_delta_m - initial_remaining_m * stroke_axis_base
                )

                cross_track_mm = float(
                    np.linalg.norm(cross_track_m) * 1000.0
                )

                if cross_track_mm > 10.0:
                    print(
                        f"Warning: Segment {index} has {cross_track_mm:.1f} mm of displacement outside "
                        " TCP-local X"
                    )
                target_reached.clear()

                with command_lock:
                    bow_state["target_mm"] = target_position_mm
                    bow_state["axis_base"] = stroke_axis_base.copy()
                    bow_state["initial_remaining_m"] = initial_remaining_m

                estimated_time = (
                    abs(initial_remaining_m) / max(max_bow_speed, 1e-4)
                )
                timeout_s = max(10.0, 4.0 * estimated_time * 5.0)
                segment_start = time.monotonic()

                while not target_reached.wait(timeout = 0.02):
                    user.check_halt()
                    check_force_worker()

                    if time.monotonic() - segment_start > timeout_s:
                        raise TimeoutError(
                            f"Bowing Segment {index} Didn't Reach its TCP-local X Target Within {timeout_s:.1f} s"
                        )

                with command_lock:
                    bow_state["target_mm"] = None
                    bow_state["axis_base"] = None
                    bow_state["initial_remaining_m"] = None

                print(f"Segment {index} complete")
    finally:
        with command_lock:
            bow_state["target_mm"] = None
            bow_state["axis_base"] = None
            bow_state["initial_remaining_m"] = None

        try: 
            forceModeManualStop()
        finally:
            force_thread.join(timeout = 3.0)

        if force_thread.is_alive():
            raise RuntimeError(
                "PID Force-Control thread Didn't Stop"
            )

    if worker_state["error"] is not None:
        raise RuntimeError(
            "PID Force-Control Worker Failed"
        ) from worker_state["error"]

# Force Control
def forceMode(
        task_frame,
        selection_vector,
        wrench,
        limits
):
    if config.simulation or not arm_config.useForce:
        return

    task_frame = np.asarray(task_frame, dtype = float).copy()
    task_frame[:3] /= 1000.0
    task_frame[3:6] = np.deg2rad(task_frame[3:6])

    rtde_io.setInputIntRegister(arm_config.force_stop_register, 0)

    script = f"""
def start_force_mode():
    zero_ftsensor()

    force_mode_set_gain_scaling(
        {arm_config.force_gain_scaling}
    )

    force_mode_set_damping(
        {arm_config.force_damping}
    )

    force_mode(
        {format_pose(task_frame)},
        {format_vector(selection_vector)},
        {format_vector(wrench)},
        {arm_config.force_type},
        {format_vector(limits)}
    )

    while True:
        if read_input_integer_register({arm_config.force_stop_register}) == 1:
            end_force_mode()
            break
        end
        sync()
    end
end

start_force_mode()
"""
    send_urscript(script, wait = 0.0)

    time.sleep(0.1)

def forceMode_scaled(
    task_frame,
    selection_vector,
    wrench,
    limits,
    force_constant,
    desired_force,
    frog_pose,
    tip_pose,
    rosin = False
):
    if config.simulation or not arm_config.useForce:
        return

    distance = distance_from_frog(frog_pose, tip_pose)

    force_z = scale_force_with_distance(
        desired_force = arm_config.bow_force,
        distance_from_frog = distance,
        force_constant = force_constant
    )

    force_z = np.clip(
        force_z,
        -arm_config.max_force,
        arm_config.max_force
    )

    force_wrench = list(as_list(wrench))
    force_wrench[0] = 0.0
    force_wrench[1] = 0.0
    force_wrench[2] = force_z
    force_wrench[3] = 0.0
    force_wrench[4] = 0.0
    force_wrench[5] = 0.0

    forceMode(
        task_frame,
        selection_vector,
        force_wrench,
        limits
    )

    print(
        f"Scaled Force: {force_z:.3f} N"
        f"(Distance: {distance:.3f} m)"
    )

force_manual_stop_event = threading.Event()
force_manual_motion_lock = threading.Lock()
force_manual_state_lock = threading.Lock()
force_manual_active = False

def forceModeManual(
    commanded_force = None,
    bow_velocity_tcp = 0.0,
    speed_mm_s = None,
    tolerance = None,
    control_period = None,
    max_adjustment_mm = None,
    acceleration = None,
    kp = None,
    ki = None,
    kd = None,
    integral_limit = None,
    derivative_filter_alpha = None,
    force_direction = None,
    feedback_state = None,
    feedback_lock = None
):
    global force_manual_active

    if config.simulation or not arm_config.useForce:
        return
    pid_settings = arm_config.manual_force_pid

    if commanded_force is None:
        commanded_force = arm_config.bow_force

    settings = {
        "speed_mm_s": speed_mm_s,
        "tolerance": tolerance,
        "control_period": control_period,
        "max_adjustment_mm": max_adjustment_mm,
        "acceleration": acceleration,
        "kp": kp,
        "ki": ki,
        "kd": kd,
        "integral_limit": integral_limit,
        "derivative_filter_alpha": derivative_filter_alpha,
        "force_direction": force_direction,
    }

    for name, value in settings.items():
        if value is None:
            if name not in pid_settings:
                raise KeyError(
                    f"arm_config.manual_force_pid is missing '{name}'"
                )
            settings[name] = pid_settings[name]

    speed_mm_s = float(settings["speed_mm_s"])
    tolerance = float(settings["tolerance"])
    control_period = float(settings["control_period"])
    max_adjustment_mm = float(settings["max_adjustment_mm"])
    acceleration = float(settings["acceleration"])
    kp = float(settings["kp"])
    ki = float(settings["ki"])
    kd = float(settings["kd"])
    integral_limit = float(settings["integral_limit"])
    derivative_filter_alpha = float(
        settings["derivative_filter_alpha"]
    )
    force_direction = float(settings["force_direction"])
    commanded_force = float(commanded_force)

    

    if commanded_force < 0:
        raise ValueError("commanded_force Must Be Non-Negative")
    if speed_mm_s <= 0:
        raise ValueError("speed_mm_s Must Be Non-Negative")
    if tolerance < 0:
        raise ValueError("tolerance Must Be Non-Negative")
    if control_period <= 0:
        raise ValueError("control_period Must Be Non-Negative")
    if max_adjustment_mm<= 0:
        raise ValueError("max_adjustement Must Be Non-Negative")
    if acceleration <= 0:
        raise ValueError("accerleration Must Be Non-Negative")
    if kp < 0 or ki < 0 or kd < 0:
        raise ValueError("kp, ki, and kd Must Be Non-Negative")
    if integral_limit < 0:
        raise ValueError("integral_limit Must Be Non-Negative")
    if not 0.0 <= derivative_filter_alpha <= 1.0:
        raise ValueError("derivative_filter_alpha Must Be Between 0 and 1")
    if force_direction not in (-1.0, 1.0):
        raise ValueError ("force_direction must be -1.0 or 1.0")

    speed_limit_m_s = speed_mm_s / 1000.0
    max_adjustment_m = max_adjustment_mm / 1000.0

    with force_manual_state_lock:
        if force_manual_active:
            raise RuntimeError("forceModeManual is Already Running")

        force_manual_active = True
        force_manual_stop_event.clear()

    integral_error = 0.0
    previous_error = None
    filtered_error_derivative = 0.0
    limit_warning_printed = False

    print("\nStarting Manual Force Control")

    try:
        start_pose = np.asarray(
            rtde_r.getActualTCPPose(),
            dtype = float
        ).flatten()

        if start_pose.size < 6:
            raise RuntimeError("Couldn't Read a Valid TCP Pose")

        start_position = start_pose[:3].copy()
        start_rotation = Rotation.from_rotvec(
            start_pose[3:6]
        ).as_matrix()

        start_z_axis_base = start_rotation[:, 2]

        last_time = time.monotonic()

        while not force_manual_stop_event.is_set():
            loop_start = time.monotonic()
            dt = max(loop_start - last_time, 1e-4)
            last_time = loop_start

            tcp_pose = np.asarray(
                rtde_r.getActualTCPPose(),
                dtype = float
            ).flatten()

            raw_tcp_force = np.asarray(
                rtde_r.getActualTCPForce(),
                dtype = float
            ).flatten()

            if tcp_pose.size < 6 or raw_tcp_force.size < 3:
                raise RuntimeError(
                    "Couldn't Read a Valid TCP Pose or Force"
                )
            corrected_force_base = raw_tcp_force[:3] - force_offset[:3]

            tcp_rotation = Rotation.from_rotvec(
                tcp_pose[3:6]
            ).as_matrix()

            force_tcp = tcp_rotation.T @ corrected_force_base[:3]
            measured_force = abs(float(force_tcp[2]))

            error = commanded_force - measured_force

            if abs(error) <= tolerance:
                error = 0.0

            if previous_error is None:
                error_derivative = 0.0
            else:
                raw_error_derivative = (error - previous_error) / dt
                filtered_error_derivative = (
                    derivative_filter_alpha * raw_error_derivative + (1.0 - derivative_filter_alpha) * filtered_error_derivative
                )
                error_derivative = filtered_error_derivative
            previous_error = error

            integral_candidate = float(np.clip(
                integral_error + error * dt,
                - integral_limit,
                integral_limit
            ))

            pid_output = (
                kp * error + ki * integral_candidate + kd * error_derivative
            )

            requested_z_speed = force_direction * pid_output
            local_z_speed = float(np.clip(
                requested_z_speed,
                -speed_limit_m_s,
                speed_limit_m_s
            ))

            saturated = not np.isclose(
                local_z_speed,
                requested_z_speed,
                atol = 1e-12
            )

            if saturated and error * pid_output > 0.0:
                integral_candidate = integral_error
                pid_output = (
                    kp * error + ki * integral_candidate + kd * error_derivative
                )

                requested_z_speed = force_direction * pid_output

                local_z_speed = float(np.clip(
                    requested_z_speed,
                    -speed_limit_m_s,
                    speed_limit_m_s
                ))

            displacement_m = float(np.dot(
                tcp_pose[:3] - start_position,
                start_z_axis_base
            ))

            current_z_axis_base = tcp_rotation[:, 2]

            speed_along_start_z = local_z_speed * float(np.dot(
                current_z_axis_base,
                start_z_axis_base
            ))

            blocked_by_limit = (
                displacement_m >= max_adjustment_m and speed_along_start_z < 0.0
            ) or (
                displacement_m <= -max_adjustment_m and speed_along_start_z < 0.0
            )

            if blocked_by_limit:
                limited_z_speed = 0.0
                integral_candidate = integral_error
                if not  limit_warning_printed:
                    print(
                        "\nMaximum Z Adjustment Reached. Holding Z Correction, Controller Remains Active."
                    )

                    limit_warning_printed = True
                else:
                    limit_warning_printed = False

                integral_error = float(integral_candidate)

                if callable(bow_velocity_tcp):
                    local_x_speed = float(bow_velocity_tcp())
                else:
                    local_x_speed = float(bow_velocity_tcp)
                if not np.isfinite(local_x_speed):
                    raise ValueError(
                        "bow_velocity_tcp Returned a Non-Finite Value"
                    )

                if feedback_state is not None:
                    if feedback_lock is None:
                        feedback_state["measured_force"] = measured_force
                        feedback_state["timestamp"] = time.monotonic()
                        feedback_state["force_tcp"] = force_tcp.tolist()
                    else:
                        with feedback_lock:
                            feedback_state["measured_force"] = measured_force
                            feedback_state["timestamp"] = time.monotonic()
                            feedback_state["force_tcp"] = force_tcp.tolist()

                velocity_base = tcp_rotation @ np.array(
                    [
                        local_x_speed,
                        0.0,
                        limited_z_speed
                    ],
                    dtype = float
                )

                velocity = [
                    float(velocity_base[0]),
                    float(velocity_base[1]),
                    float(velocity_base[2]),
                    0.0,
                    0.0,
                    0.0
                ]

                with force_manual_motion_lock:
                    if force_manual_stop_event.is_set():
                        break

                    rtde_c.speedL(
                        velocity,
                        acceleration,
                        control_period
                    )

                elapsed = time.monotonic() - loop_start
                remaining_sleep = control_period - elapsed

                if remaining_sleep > 0:
                    time.sleep(remaining_sleep)

    finally:
        try:
            with force_manual_motion_lock:
                rtde_c.speedStop()
        finally:
            with force_manual_state_lock:
                force_manual_active = False

        print("\nManual Force Control Stopped")

def forceModeManualStop():
    force_manual_stop_event.set()
    with force_manual_motion_lock:
        rtde_c.speedStop()

def prepare_force_manual(
    commanded_force=None,
    timeout=None,
    stable_time=0.3,
    sample_period=0.02
):
    if config.simulation or not arm_config.useForce:
        return True

    if commanded_force is None:
        commanded_force = arm_config.bow_force

    if timeout is None:
        timeout = arm_config.force_prepare_timeout

    if timeout <= 0:
        raise ValueError("timeout must be positive")
    if stable_time <= 0:
        raise ValueError("stable_time must be positive")
    if sample_period <= 0:
        raise ValueError("sample_period must be positive")

    tolerance = float(
        arm_config.manual_force_pid["tolerance"]
    )

    feedback_state = {}
    feedback_lock = threading.Lock()
    worker_error = {"error": None}

    def controller_worker():
        try:
            forceModeManual(
                commanded_force=commanded_force,
                bow_velocity_tcp=0.0,
                feedback_state=feedback_state,
                feedback_lock=feedback_lock
            )
        except BaseException as exc:
            worker_error["error"] = exc

    controller_thread = threading.Thread(
        target=controller_worker,
        name="force-preparation-controller",
        daemon=True
    )

    print(
        f"\nPreparing target force: {commanded_force:.3f} N"
    )

    controller_thread.start()

    start_time = time.monotonic()
    within_tolerance_since = None
    last_printed_sample_time = None
    prepared = False

    try:
        while time.monotonic() - start_time < timeout:
            if worker_error["error"] is not None:
                raise RuntimeError(
                    "Force-preparation controller failed"
                ) from worker_error["error"]

            if not controller_thread.is_alive():
                raise RuntimeError(
                    "Force-preparation controller stopped unexpectedly"
                )

            with feedback_lock:
                measured_force = feedback_state.get("measured_force")
                sample_time = feedback_state.get("timestamp")

            if measured_force is None or sample_time is None:
                time.sleep(sample_period)
                continue

            if sample_time != last_printed_sample_time:
                print(
                    f"Force preparation | "
                    f"Target: {commanded_force:.3f} N | "
                    f"Measured TCP Fz: {measured_force:.3f} N",
                    flush=True
                )
                last_printed_sample_time = sample_time

            in_band = (
                abs(measured_force - commanded_force) <= tolerance
            )

            if in_band:
                if within_tolerance_since is None:
                    within_tolerance_since = time.monotonic()

                elif (
                    time.monotonic() - within_tolerance_since
                    >= stable_time
                ):
                    prepared = True
                    break
            else:
                within_tolerance_since = None

            time.sleep(sample_period)

    finally:
        forceModeManualStop()
        controller_thread.join(timeout=3.0)

    if controller_thread.is_alive():
        raise RuntimeError(
            "Force-preparation controller did not stop"
        )

    if worker_error["error"] is not None:
        raise RuntimeError(
            "Force-preparation controller failed"
        ) from worker_error["error"]

    if prepared:
        print("\nTarget force prepared")
        return True

    print("\nForce preparation timed out")
    return False


def force_preparation_menu():
    while True:
        choice = input(
            "\nTarget force was not reached:\n"
            " [M] Move on anyway\n"
            " [T] Try again\n"
            " [E] Exit program\n"
            "> "
        ).strip().lower()

        if choice in {"m", "move"}:
            return "move"

        if choice in {"t", "try"}:
            return "try"

        if choice in {"e", "exit", "quit"}:
            return "exit"

        print("Invalid input, try again")


def prepare_force(
    task_frame,
    selection_vector,
    wrench,
    limits,
    force_constant,
    desired_force,
    frog_pose,
    tip_pose
):
    if config.simulation or not arm_config.useForce:
        return True

    task_frame = np.asarray(task_frame, dtype = float).copy()
    task_frame[:3] /= 1000.0
    task_frame[3:6] = np.deg2rad(task_frame[3:6])

    distance = distance_from_frog(frog_pose, tip_pose)
    force_magnitude = desired_force + force_constant * distance
    force_magnitude = np.clip(force_magnitude, 0.0, arm_config.max_force)
    force_z = -force_magnitude

    task_rotation = Rotation.from_rotvec(
        task_frame[3:6]
    ).as_matrix()
    task_z = task_rotation[:, 2]

    prepare_limits = np.asarray(
        limits,
        dtype = float
    ).copy()
    prepare_limits[2] = arm_config.force_z_speed_limit

    tolerance = arm_config.force_tolerance
    timeout = arm_config.force_prepare_timeout

    rtde_io.setInputIntRegister(arm_config.force_stop_register, 0)

    send_urscript("write_output_integer_register(12, 0)", wait = 0.0)

    script = f"""
def prepare_force():
    force_mode_set_gain_scaling({arm_config.force_gain_scaling})
    force_mode_set_damping({arm_config.force_damping})
    
    force_mode(
        {format_pose(task_frame)},
        {format_vector(selection_vector)},
        [0, 0, {force_z}, 0, 0, 0],
        {arm_config.force_type},
        {format_vector(prepare_limits)}
    )

    start_time = get_steptime()
    force_ready = False

    while True:
        if read_input_integer_register({arm_config.force_stop_register}) == 1:
            end_force_mode()
            write_output_integer_register(12, 2)
            break
        end

        tcp_force = get_tcp_force()
        task_force = (
            tcp_force[0] * {task_z[0]:.10f} +
            tcp_force[1] * {task_z[1]:.10f} +
            tcp_force[2] * {task_z[2]:.10f}
        )

        measured_applied_force = -task_force

        force_error = measured_applied_force - ({force_z:.10f})

        if abs(force_error) <= {tolerance:.10f}:
            force_ready = True
            write_output_integer_register(12, 1)
            break
        end
  
        if get_steptime() - start_time > {timeout:.3f}:
            write_output_integer_register(12, 2)
            end_force_mode()
            break
        end

        sync()
    end
    
    if force_ready:
        while True:
            if read_input_integer_register({arm_config.force_stop_register}) == 1:
                end_force_mode()
                write_output_integer_register(12, 0)
                break
            end

            sync()
        end
    end
end

prepare_force()
"""

    send_urscript(
        script,
        wait = 0.0
    )

    start_time = time.time()

    while(time.time() - start_time < arm_config.force_prepare_timeout + 1.0):
        status = rtde_r.getOutputIntRegister(12)

        if status == 1:
            print("\nForce Prepared")
            return True

        if status == 2:
            print("Force Preparation Failed")
            return False
        
        time.sleep(0.01)

    print("Force Preparation Timed Out")
    return False

def force_preparation_menu():
    while True:
        choice = input(
            "\nForce Preparation Failed:\n"
            " [M] Move On Anyway\n"
            " [T] Try Again\n"
            " [E] Exit Program\n"
        ).strip().lower()

        if choice in {"m", "move"}:
            print("Moving On Without Successful Force Preparation")
            return "move"

        if choice in {"t", "try"}:
            print("Trying Force Preparation Again")
            return "try"

        if choice in {"e", "exit"}:
            print("Exiting Program")
            return "exit"
        else:
            print("Invalid Input, Try Again")
   
def forceModeStop():
    if config.simulation or not arm_config.useForce:
        return

    print("\nStopping Force Mode")

    rtde_io.setInputIntRegister(arm_config.force_stop_register, 1)
    time.sleep(0.1)

    rtde_io.setInputIntRegister(arm_config.force_stop_register, 0)

# Connection Utilities
def isConnected():
    if config.simulation:
        return True
    return rtde_r.isConnected()

def reconnect():
    if config.simulation:
        return True
    return rtde_r.reconnect()

def disconnect():
    if config.simulation:
        return
    rtde_r.disconnect()

# Timing Utilities
def initPeriod():
    if config.simulation:
        return None
    return rtde_r.initPeriod()

def waitPeriod(t_start):
    if config.simulation:
        return
    rtde_r.waitPeriod(t_start)

def wait_script_complete(register = 12, timeout = 30.0):
    if config.simulation:
        return True

    start_time = time.time()

    while time.time() - start_time < timeout:
        value = rtde_r.getOutputIntRegister(register)

        if value == 1:
            return True

        time.sleep(0.01)

    return False

# Robot State
def getActualTCPPose():
    if config.simulation:
        return Pose_2_TxyzRxyz(robot.Pose())
    return rtde_r.getActualTCPPose()

def getPose():
    if config.simulation:
        return robot.Pose()
    return rtde_r.getActualTCPPose()

def getJoints():
    if config.simulation:
        return robot.Joints()
    return rtde_r.getActualQ()

def getCurrentJoints():
    if config.simulation:
        return np.array(robot.Joints().list(), dtype = float)
    else:
        return np.array(rtde_r.getActualQ(), dtype = float)

def generate_task_frame():
    tcp_pose = np.asarray(getActualTCPPose(), dtype = float).copy()
    tcp_pose[:3] *= 1000.0
    tcp_pose[3:6] = np.degrees(tcp_pose[3:6])
    return tcp_pose.tolist()

def get_tcp_task_frame(position):
    position = np.asarray(position, dtype = float)

    if position.shape != (3,):
        raise ValueError(
            f"Expected 3 Position Values, Got {position}"
        )

    tcp_pose = np.asarray(
        getActualTCPPose(),
        dtype = float
    )

    return np.array([
        position[0],
        position[1],
        position[2],
        tcp_pose[3],
        tcp_pose[4],
        tcp_pose[5],
    ], dtype = float)

# Robot Shutdown
def stop():
    if config.simulation:
        return

    if arm_config.useForce:
        send_urscript(
            "stopl(1.2)\n"
            "end_force_mode()"
        )
    else:
        send_urscript(
            "stopl(1.2)"
        )

# Calculations
def make_simple_bow_poses(
    frog_pose,
    stroke_length_mm,
    stroke_axis="x",
    stroke_direction=-1.0,
    tcp_y_offset_mm=0.0,
    z_offset_mm=0.0,
    pitch_deg=0.0,
    bow_roll_deg=0.0
):
    frog_pose = np.asarray(
        as_list(frog_pose),
        dtype=float
    ).flatten()

    if frog_pose.shape != (6,):
        raise ValueError("frog_pose must contain 6 values")

    if not np.all(np.isfinite(frog_pose)):
        raise ValueError("frog_pose contains non-finite values")

    stroke_length_mm = float(stroke_length_mm)
    stroke_direction = float(stroke_direction)
    tcp_y_offset_mm = float(tcp_y_offset_mm)
    z_offset_mm = float(z_offset_mm)
    pitch_deg = float(pitch_deg)
    bow_roll_deg = float(bow_roll_deg)
    stroke_axis = str(stroke_axis).lower()

    if stroke_axis not in ("x", "y"):
        raise ValueError("stroke_axis must be 'x' or 'y'")

    if not np.isfinite(stroke_length_mm) or stroke_length_mm <= 0:
        raise ValueError(
            "stroke_length_mm must be positive and finite"
        )

    if stroke_direction not in (-1.0, 1.0):
        raise ValueError(
            "stroke_direction must be +1.0 or -1.0"
        )

    if not np.all(np.isfinite([
        tcp_y_offset_mm,
        z_offset_mm,
        pitch_deg,
        bow_roll_deg
    ])):
        raise ValueError(
            "Stroke offsets, pitch, and roll must be finite"
        )

    # Convert the calibrated frog rotation vector from degrees to radians.
    frog_rotation = Rotation.from_rotvec(
        np.deg2rad(frog_pose[3:6])
    )

    # Position offsets are calculated in the calibrated frog TCP frame.
    frog_rotation_matrix = frog_rotation.as_matrix()

    # Compose roll as a rotation about the frog TCP's local X axis.
    local_roll = Rotation.from_rotvec(
        np.deg2rad([bow_roll_deg, 0.0, 0.0])
    )
    bow_rotation = frog_rotation * local_roll

    # Store the resulting orientation in the project's degree convention.
    bow_orientation_deg = np.rad2deg(
        bow_rotation.as_rotvec()
    )

    # Select the TCP-local stroke axis. For the usual X stroke, local Y is
    # the adjustable position offset, e.g. relative to the bridge.
    stroke_index = 0 if stroke_axis == "x" else 1
    offset_index = 1 if stroke_axis == "x" else 0

    def pose_at_fraction(fraction):
        # Begin with zero displacement in the frog TCP frame.
        local_position = np.zeros(3, dtype=float)

        # Apply the lateral offset consistently across the entire stroke.
        local_position[offset_index] = tcp_y_offset_mm

        # Move from the frog toward the derived tip.
        local_position[stroke_index] = (
            stroke_direction * stroke_length_mm * fraction
        )

        # Add any extra vertical slope specified by pitch.
        local_position[2] += (
            stroke_direction
            * stroke_length_mm
            * fraction
            * np.tan(np.deg2rad(pitch_deg))
        )

        # Rotate the position displacement into robot-base coordinates.
        position_base = (
            frog_pose[:3]
            + frog_rotation_matrix @ local_position
        )

        # Cancel the base-frame Z movement caused by the TCP-local lateral offset.
        # This keeps Y-offset trials at the same base-frame height.
        lateral_offset_base_z_mm = (
            frog_rotation_matrix[2, offset_index]
            * tcp_y_offset_mm
        )
        position_base[2] -= lateral_offset_base_z_mm

        # Apply the per-string Z calibration uniformly to the full stroke.
        # Positive means down in robot base-frame Z; negative means up.
        position_base[2] -= z_offset_mm

        pose = frog_pose.copy()
        pose[:3] = position_base
        pose[3:6] = bow_orientation_deg

        return pose.tolist()

    return {
        "frog": pose_at_fraction(0.0),
        "middle": pose_at_fraction(0.5),
        "tip": pose_at_fraction(1.0),
    }

def make_simple_bow_path(
    bow_poses,
    start_pos,
    start_dir=None
):
    if start_pos == "frog":
        return [
            bow_poses["frog"],
            bow_poses["tip"],
            bow_poses["frog"],
        ]

    if start_pos == "tip":
        return [
            bow_poses["tip"],
            bow_poses["frog"],
            bow_poses["tip"],
        ]

    if start_pos == "middle":
        if start_dir == "upbow":
            return [
                bow_poses["middle"],
                bow_poses["frog"],
                bow_poses["tip"],
                bow_poses["middle"],
            ]

        if start_dir == "downbow":
            return [
                bow_poses["middle"],
                bow_poses["tip"],
                bow_poses["frog"],
                bow_poses["middle"],
            ]

        raise ValueError(
            "start_dir must be 'upbow' or 'downbow' when starting at middle"
        )

    raise ValueError("start_pos must be 'frog', 'middle', or 'tip'")


def move_to_bow_start(
    hover_pose,
    start_pose,
    approach_height_mm,
    speed,
    acceleration
):
    hover_pose = np.asarray(
        as_list(hover_pose),
        dtype=float
    ).flatten()

    start_pose = np.asarray(
        as_list(start_pose),
        dtype=float
    ).flatten()

    if hover_pose.shape != (6,) or start_pose.shape != (6,):
        raise ValueError(
            "hover_pose and start_pose must each contain 6 values"
        )

    if not np.all(np.isfinite(hover_pose)):
        raise ValueError("hover_pose contains non-finite values")

    if not np.all(np.isfinite(start_pose)):
        raise ValueError("start_pose contains non-finite values")

    approach_height_mm = float(approach_height_mm)

    if not np.isfinite(approach_height_mm) or approach_height_mm <= 0:
        raise ValueError(
            "approach_height_mm must be positive and finite"
        )

    # The approach point is above the contact/start pose in base-frame Z.
    approach_pose = start_pose.copy()
    approach_pose[2] += approach_height_mm

    # Keep travel at least as high as hover and the required approach point.
    travel_z_mm = max(
        float(hover_pose[2]),
        float(approach_pose[2])
    )

    print(
        f"\nHover base Z: {hover_pose[2]:.2f} mm | "
        f"Approach base Z: {approach_pose[2]:.2f} mm | "
        f"Travel base Z: {travel_z_mm:.2f} mm"
    )

    # Only raise at hover when the selected approach point is higher than
    # the calibrated hover pose. This is needed for some string calibrations.
    if travel_z_mm > hover_pose[2] + 0.5:
        raised_hover_pose = hover_pose.copy()
        raised_hover_pose[2] = travel_z_mm

        print("\nApproach point is above hover; raising vertically at hover")
        moveL(
            raised_hover_pose.tolist(),
            speed,
            acceleration
        )

    # Move to target X/Y and bow orientation while holding the safe travel Z.
    travel_pose = start_pose.copy()
    travel_pose[2] = travel_z_mm

    print("\nMoving to selected X/Y and bow orientation at travel height")
    moveL(
        travel_pose.tolist(),
        speed,
        acceleration
    )

    # Move vertically to the approach pose. This can be upward or downward
    # depending on the calibration, although normally it is downward.
    print("\nMoving vertically to the approach position")
    moveL(
        approach_pose.tolist(),
        speed,
        acceleration
    )

    return approach_pose.tolist()

def run_simple_bow_trial(
    bow_path,
    hover_pose,
    approach_height_mm,
    approach_speed,
    approach_acceleration,
    bow_speed,
    bow_acceleration,
    cycles,
    csv_path=None,
    csv_metadata=None,
    autonomous = False,
    start_from_approach=False,
    return_to_hover=True
):
    if config.simulation and csv_path is not None:
        raise RuntimeError(
            "CSV force collection requires the real robot"
        )

    if len(bow_path) < 2:
        raise ValueError("bow_path must contain at least two poses")

    if cycles <= 0:
        raise ValueError("cycles must be positive")

    bow_path = [
        np.asarray(as_list(pose), dtype=float).flatten()
        for pose in bow_path
    ]

    for index, pose in enumerate(bow_path):
        if pose.shape != (6,) or not np.all(np.isfinite(pose)):
            raise ValueError(
                f"bow_path pose {index} must be a finite 6-value pose"
            )

    hover_pose = np.asarray(
        as_list(hover_pose),
        dtype = float
    ).flatten()

    if hover_pose.shape != (6,):
        raise ValueError("hover_pose must contain 6 values")

    approach_pose = bow_path[0].copy()
    approach_pose[2] += float(approach_height_mm)

    if not autonomous:
        user.beep()
        user.wait_for_enter("Move to Selected Bow Start Position")

    if start_from_approach:
        travel_pose = approach_pose.copy()

        current_pose = current_pose_mm()
        travel_pose[2] = max(
            float(current_pose[2]),
            float(approach_pose[2])
        )


        moveL(
            travel_pose.tolist(),
            approach_speed,
            approach_acceleration
        )

        # Lower vertically to this trial's approach point if needed.
        if abs(travel_pose[2] - approach_pose[2]) > 0.5:
            moveL(
                approach_pose.tolist(),
                approach_speed,
                approach_acceleration
            )

    else:

        approach_pose = np.asarray(move_to_bow_start(
            hover_pose=hover_pose,
            start_pose=bow_path[0],
            approach_height_mm=approach_height_mm,
            speed=approach_speed,
            acceleration=approach_acceleration
        ), dtype=float)

    if not autonomous:
        user.beep()
        user.wait_for_enter(
            "Keep the bow clear of the violin, then zero the force sensor"
        )

    force_offset = zero_force_sensor()
    set_force_offset(force_offset)

    force_monitor = None
    recorder = None

    if csv_path is not None:
        recorder = start_force_csv_recorder(
            csv_path=csv_path,
            metadata=csv_metadata or {},
            sample_rate_hz=float(
                getattr(config, "rtde_freq", 500.0)
            ),
            show_graph=True
        )
    elif not config.simulation:
        force_monitor = start_force_monitor(
            interval=1.0 / float(
                getattr(config, "rtde_freq", 500.0)
            ),
            show_graph=True
        )

    try:
        if not autonomous:
            user.beep()
            user.wait_for_enter("Move Onto String")
    
        moveL(
            bow_path[0].tolist(),
            approach_speed,
            approach_acceleration
        )

        if not autonomous:
            user.beep()
            user.wait_for_enter("Start Bowing")

        for cycle in range(cycles):
            user.check_halt()

            print(
                f"\n=== BOWING CYCLE "
                f"{cycle + 1}/{cycles} ===",
                flush=True
            )

            for segment_index in range(1, len(bow_path)):
                user.check_halt()

                moveL(
                    bow_path[segment_index].tolist(),
                    bow_speed,
                    bow_acceleration
                )

                print(
                    f"Segment {segment_index} complete",
                    flush=True
                )
        

    except Exception:
        # Abort safely on motion or connection errors; don't continue the sweep.
        try:
            stop()
        except Exception:
            pass
        raise

    finally:
        if recorder is not None:
            stop_force_csv_recorder(recorder)

        if force_monitor is not None:
            stop_force_monitor(force_monitor)

    if not autonomous:
        user.beep()
        user.wait_for_enter("Lift Bow")

    # Lift back to the raised approach pose.
    moveL(
        approach_pose.tolist(),
        approach_speed,
        approach_acceleration
    )

    # Normal runs return to hover. Sweep trials remain at approach height
    # for the next condition.
    if return_to_hover:
        moved_to_hover = moveJ_safe(
            arm_config.data["violin_hover_joints"],
            arm_config.joint_speed,
            arm_config.joint_acceleration,
            hover_pose.tolist()
        )

        if moved_to_hover is False:
            raise RuntimeError(
                "Could not safely return to violin hover position"
            )

    return approach_pose.tolist()



def solveIK(pose, reference = None):
    if config.simulation:
        pose = np.asarray(
            as_list(pose),
            dtype = float
        ).flatten()

        if pose.size != 6:
            raise ValueError(
                f"solveIK Expected 6 Pose Values, Got {pose}"
            )

        sim_pose = pose.copy()
        sim_pose[3:6] = np.deg2rad(sim_pose[3:6])
        target_tcp_pose = TxyzRxyz_2_Pose(sim_pose.tolist()) 
        tool_pose = robot.PoseTool()
        target_flange_pose = target_tcp_pose * tool_pose.inv()
        original_joints = np.asarray(robot.Joints().list(), dtype = float)

        if reference is not None:
            reference = np.asarray(
                as_list(reference),
                dtype = float
            ).flatten()

            if reference.size != 6:
                raise ValueError("solveIK Reference Must Contain 6 Joint Values")

            robot.setJoints(reference.tolist)

        q = robot.SolveIK(target_flange_pose)

        if q is None:
            raise RuntimeError(f"IK Failed for Pose:\n{pose}")

        q_array = np.asarray(q.list(), dtype = float).flatten()

        if q_array.size != 6:
            raise RuntimeError(
                f"IK Returned {q_array.size} Joint Values:\n{q_array}"
            )

        q_degrees = np.asarray(q_array, dtype = float)

        print("\n=== SIMULATION IK ===")
        print("Pose:")
        print(np.round(pose, 3))

        if reference is not None:
            print("Reference Joints:")
            print(np.round(reference, 3))

        print("IK Joints:")
        print(np.round(q_degrees, 3))

        return q_degrees

    pose = np.asarray(as_list(pose), dtype = float)

    if pose.shape != (6,):
        raise ValueError(
            f"solveIK Expected 6 Pose Values, "
            f"Got {pose}"
        )

    target_pose = pose.copy()
    target_pose[:3] /= 1000.0
    target_pose[3:6] = np.deg2rad(target_pose[3:6])

    if reference is None:
        qnear = np.asarray(rtde_r.getActualQ(), dtype = float)
    else:
        reference = np.asarray(as_list(reference), dtype = float)

        if reference.shape !=(6,):
            raise ValueError(
                "solveIK Reference Must Contain 6 Joint Values"
            )

        qnear = np.deg2rad(reference)

    print("\n=== REAL UR7e IK ===")

    print("\nOriginal Pose (mm / deg):")
    print(np.round(pose, 6))

    print("\nIK Pose (m / rad):")
    print(np.round(target_pose, 6))

    print("\nqnear (deg):")
    print(np.round(np.degrees(qnear), 3))

    

    q = solveIK_urscript(target_pose, qnear)

    if q is None:
        raise RuntimeError(
            f"IUR7e Controller Reports No IK Solutions for Pose {pose}"
        )

    print("\nRaw IK Result:")
    print(q)

    return np.degrees(q)

ik_status_register = 19
ik_result_register = range(13, 19)

def solveIK_urscript(
    target_pose,
    qnear,
    max_position_error = 1e-5,
    max_orientation_error = 1e-3,
    timeout = 5.0
):
    if config.simulation: 
        raise RuntimeError("solveIK_urscript Isn't Valid in Simulation Mode")

    pose_arg = format_pose(target_pose)
    qnear_arg = format_vector(qnear)

    send_urscript(
        f"write_output_integer_register({ik_status_register}, 0)",
        wait = 0.0
    )

    script = (
        f"if get_inverse_kin_has_solution({pose_arg}, {qnear_arg}, "
        f"{max_position_error}, {max_orientation_error}):\n"
        f"  local q = get_inverse_kin({pose_arg}, {qnear_arg}, "
        f"{max_position_error}, {max_orientation_error})\n"
        f"  write_output_float_register(13, q[0])\n"
        f"  write_output_float_register(14, q[1])\n"
        f"  write_output_float_register(15, q[2])\n"
        f"  write_output_float_register(16, q[3])\n"
        f"  write_output_float_register(17, q[4])\n"
        f"  write_output_float_register(18, q[5])\n"
        f"  write_output_integer_register({ik_status_register}, 1)\n"
        f"else:\n"
        f"  write_output_integer_register({ik_status_register}, 2)\n"
        f"end"
    )

    send_urscript(script, wait = 0.0)

    status = 0
    start_time = time.time()

    while time.time() - start_time < timeout:
        status = rtde_r.getOutputIntRegister(ik_status_register)

        if status != 0:
            break
        time.sleep(0.01)

    if status == 0:
        raise RuntimeError(
            "solveIK_urscript Timed OUt Waiting for Controller Response"
        )

    if status == 2:
        return None

    return np.array(
        [rtde_r.getOutputDoubleRegister(i) for i in ik_result_register],
        dtype = float
    )

def interpolate_data_collection_z_correction(y_offset_mm, anchors):
    """
    Interpolate additional base-frame Z correction from sweep Y-offset
    calibration points. Positive correction means down.
    """
    points = sorted(
        (float(y), float(z))
        for y, z in anchors.items()
    )

    if not points:
        raise ValueError(
            "data_collection_z_correction_by_y_mm cannot be empty"
        )

    y_values = np.asarray([point[0] for point in points], dtype=float)
    z_values = np.asarray([point[1] for point in points], dtype=float)
    y_offset_mm = float(y_offset_mm)

    # Do not silently extrapolate beyond the calibrated correction range.
    if y_offset_mm < y_values[0] or y_offset_mm > y_values[-1]:
        raise ValueError(
            f"Sweep Y offset {y_offset_mm:.2f} mm is outside the Z-correction "
            f"anchor range [{y_values[0]:.2f}, {y_values[-1]:.2f}] mm. "
            "Add an anchor in run.py for this offset range."
        )

    if len(points) == 1:
        if not np.isclose(y_offset_mm, y_values[0]):
            raise ValueError(
                "With one Z-correction anchor, the sweep Y offset must "
                "exactly match that anchor."
            )
        return float(z_values[0])

    return float(np.interp(y_offset_mm, y_values, z_values))

def get_middle_pose(string):
    frog = np.array(arm_config.data["string_paths"][string]["frog"])
    tip = np.array(arm_config.data["string_paths"][string]["tip"])
    middle = frog.copy()

    middle[:3] = (frog[:3] + tip[:3])/2
    middle[3:6] = frog[3:6]

    return middle

def get_middle_joints(string):
    middle_pose = get_middle_pose(string)

    frog_joints = np.asarray(
        arm_config.data["joint_paths"][string]["frog"],
        dtype = float
    )

    tip_joints = np.asarray(
        arm_config.data["joint_paths"][string]["tip"],
        dtype = float
    )

    qnear_candidates = [
        frog_joints,
        tip_joints,
        (frog_joints + tip_joints) / 2.0
    ]

    print("\n=== MIDDLE IK SEARCH ===")
    print("Middle Pose:")
    print(np.round(middle_pose, 3))

    for index, qnear in enumerate(qnear_candidates):
        print(f"\nTrying qnear {index + 1}:")
        print(np.round(qnear, 3))

        try:
            q = solveIK(middle_pose, reference=qnear)

            if q is not None and len(q) == 6:
                print("Middle IK Found:")
                print(np.round(q, 3))
                return q

        except Exception as e:
            print(f"IK seed {index + 1} failed: {e}")

    raise RuntimeError(
        "Could not find a valid real-robot IK solution "
        "for calculated middle pose."
    )

def distance_from_task_frame(task_frame):
    task_frame = np.asarray(task_frame, dtype = float)

    if task_frame.shape != (6,):
        raise ValueError(
            f"Expected 6 Task-Frae Values, Got {task_frame}"
        )

    tcp_pose = np.asarray(
        getActualTCPPose(),
        dtype = float
    ).copy()

    tcp_pose[:3] *= 1000.0
    tcp_pose[3:6] = np.degrees(tcp_pose[3:6])

    delta_base = tcp_pose[:3] - task_frame[:3]

    R_task = Rotation.from_rotvec(
        np.deg2rad(task_frame[3:6])
    ).as_matrix()

    delta_task = R_task.T @ delta_base
    distance_m = (delta_task[0] / 1000.0)

    return distance_m

def distance_from_frog(
    frog_pose,
    tip_pose
):
    frog_pose = np.asarray(frog_pose, dtype = float)
    tip_pose = np.asarray(tip_pose, dtype = float)
    tcp_pose = np.asarray(getActualTCPPose(), dtype = float).copy()
    tcp_position = tcp_pose[:3] * 1000.0

    bow_vector = tip_pose[:3] - frog_pose[:3]
    bow_length = np.linalg.norm(bow_vector)

    if bow_length < 1e-9:
        raise ValueError("Frog and Tip Positions are Identical")

    bow_direction = bow_vector / bow_length

    tcp_from_frog = tcp_position - frog_pose[:3]

    distance_mm = np.dot(
        tcp_from_frog,
        bow_direction
    )

    distance_mm = np.clip(
        distance_mm,
        0.0,
        bow_length
    )

    return distance_mm / 1000.0

def scale_force_with_distance(
    desired_force,
    distance_from_frog,
    force_constant
):
    force = desired_force + force_constant * distance_from_frog
    # + damping_constant * speed

    return force


# Collision Avoidance
def point_box_distance(point, obstacle):
    point = np.asarray(point, dtype = float)
    minimum = np.asarray(obstacle["min"], dtype = float)
    maximum = np.asarray(obstacle["max"], dtype = float)
    closest = np.maximum(minimum, np.minimum(point, maximum))

    return np.linalg.norm(point - closest)

def get_bow_direction():
    tcp_pose = np.asarray(
        getActualTCPPose(),
        dtype = float
    )

    rotation_vector = tcp_pose[3:6]

    R_tcp = Rotation.from_rotvec(
        rotation_vector
    ).as_matrix()

    local_direction = np.array([
        -1.0,
        0.0,
        0.0
    ])

    bow_direction = R_tcp @ local_direction

    return bow_direction / np.linalg.norm(bow_direction)

def bow_line(
    tcp_position,
    bow_direction
):
    tcp_position = np.asarray(tcp_position, dtype = float)
    bow_direction = np.asarray(bow_direction, dtype = float)

    norm = np.linalg.norm(bow_direction)

    if norm < 1e-12:
        raise ValueError("Bow Direction Can't Be Zero")

    bow_direction = bow_direction / norm
    bow_tip = tcp_position + bow_direction * arm_config.bow_length

    return tcp_position, bow_tip

def get_obstacles():
    if config.simulation:
        return cal.simulation.get(
            "obstacles",
            []
        )
    return cal.real.get("obstacles", [])

def current_pose_mm():
    pose = np.asarray(as_list(getActualTCPPose()), dtype = float).copy()
    pose[:3] *= 1000.0
    return pose

def collision_pose(raw_pose):
    pose = np.asarray(as_list(raw_pose), dtype = float).copy()
    pose[3:6] = np.deg2rad(pose[3:6])
    return pose

def find_bow_collision(
        start_pose,
        end_pose,
        safety_distance = None,
        sample_spacing = None
):
    start_pose = np.asarray(start_pose, dtype = float)
    end_pose = np.asarray(end_pose, dtype = float)

    if start_pose.shape != (6,):
        raise ValueError("find_bow_collision start_pose Must Contain 6 Values")

    if end_pose.shape != (6,):
            raise ValueError("find_bow_collision end_pose Must Contain 6 Values")

    if safety_distance is None:
        safety_distance = (arm_config.collision_radius)

    if sample_spacing is None:
        sample_spacing =(arm_config.sample_spacing)

    start_position = start_pose[:3]
    end_position = end_pose[:3]

    path_length = np.linalg.norm(end_position - start_position)

    if path_length < 1e-9:
        num_samples = 1
    else:
        num_samples = max(
            2,
            int(np.ceil(path_length/sample_spacing) + 1)
        )

    start_rotvec = start_pose[3:6]
    end_rotvec = end_pose[3:6]

    for alpha in np.linspace(
        0.0,
        1.0,
        num_samples
    ):
        tcp_position = (
            (1.0 - alpha) * start_position + alpha * end_position
        )

        rotvec = (
            (1.0 - alpha) * start_rotvec + alpha * end_rotvec
        )

        R_tcp = Rotation.from_rotvec(rotvec).as_matrix()

        bow_direction = (
            R_tcp @ np.array([
                -1.0,
                0.0,
                0.0
            ])
        )

        bow_direction /= np.linalg.norm(bow_direction)

        bow_start = tcp_position.copy()

        bow_end = (bow_start + bow_direction * arm_config.bow_length)

        bow_length = np.linalg.norm(bow_end - bow_start)

        bow_samples = max(
            2,
            int(np.ceil(bow_length / sample_spacing)) + 1
        )

        for beta in np.linspace(
            0.0,
            1.0,
            bow_samples
        ):
            bow_point = (
                (1.0 - beta) * bow_start + beta * bow_end
            )

            for obstacle in get_obstacles():
                if not isinstance(obstacle, dict):
                    continue

                minimum = np.asarray(obstacle["min"], dtype = float)
                maximum = np.asarray(obstacle["max"], dtype = float)
                closest = np.maximum(minimum, np.minimum(bow_point, maximum))

                distance = np.linalg.norm(bow_point - closest)

                if distance < safety_distance:
                    print("\nBow Collision Detected")
                    print("Bow Point:", np.round(bow_point, 2))
                    print("Obstacle:", obstacle)
                    print("Distance:", distance)
                    return obstacle

    return None

def generate_avoidance_waypoint(
    start,
    end,
    obstacle,
    excluded_faces = None
):
    start = np.asarray(start, dtype = float)
    end = np.asarray(end, dtype = float)
    minimum = np.asarray(obstacle["min"], dtype = float)
    maximum = np.asarray(obstacle["max"], dtype = float)

    direction = end - start
    direction_norm = np.linalg.norm(direction)

    if direction_norm < 1e-9:
        return start.copy(), None

    direction = direction / direction_norm
    center = (minimum + maximum) / 2.0

    projection = np.dot(
        center - start,
        direction
    )

    closest = start + projection * direction

    distances = np.array([
        abs(closest[0] - minimum[0]),
        abs(maximum[0] - closest[0]),
        abs(closest[1] - minimum[1]),
        abs(maximum[1] - closest[1]),
        abs(closest[2] - minimum[2]),
        abs(maximum[2] - closest[2]),
    ])

    if excluded_faces is not None:
        for face_index in excluded_faces:
            distances[face_index] = np.inf

    face = int(np.argmin(distances))
    waypoint = closest.copy()
    margin = (
        arm_config.collision_radius + arm_config.waypoint_offset
    )

    if face == 0:
        waypoint[0] = minimum[0] - margin

    elif face == 1:
        waypoint[0] = maximum[0] + margin

    elif face == 2:
        waypoint[1] = minimum[1] - margin

    elif face == 3:
        waypoint[1] = maximum[1] + margin

    elif face == 4:
        waypoint[2] = minimum[2] - margin

    elif face == 5:
        waypoint[2] = maximum[2] + margin

    return waypoint, face

def pose_with_position(pose, position):
    new_pose = np.asarray(
        pose,
        dtype = float
    ).copy()

    new_pose[:3] = position

    return new_pose

def move_around_obstacle(
        start_position,
        end_position,
        obstacle,
        raw_target_pose,
        speed,
        acceleration,
        excluded_faces = None
):
    waypoint_position, face_used = generate_avoidance_waypoint(
        start_position,
        end_position,
        obstacle,
        excluded_faces = excluded_faces
    )

    waypoint_pose = pose_with_position(
        raw_target_pose,
        waypoint_position
    )

    print(
        "Routing Through Avoidance Waypoint:",
        np.round(waypoint_position, 2)
    )

    moveL(
        waypoint_pose.tolist(),
        speed,
        acceleration
    )

    return waypoint_position, face_used

def resolve_bow_path(
        start_pose,
        end_pose,
        raw_target_pose,
        speed,
        acceleration,
        safety_distance = None,
        max_attempts = 5
):
    current_start = np.asarray(start_pose, dtype = float).copy()
    excluded_faces_by_obstacle = {}

    for attempt in range(1, max_attempts + 1):
        obstacle = find_bow_collision(
            current_start,
            end_pose,
            safety_distance = safety_distance
        )

        if obstacle is None:
            print(
                "Path Clear After Avoidance"
                if attempt > 1 else
                "Path Clear"
            )

            return True

        print(
            f"\nPath Blocked by Obstacle"
            f"(Avoidance Attempt: {attempt}/{max_attempts})"
        )

        obstacle_key = (
            tuple(obstacle["min"]),
            tuple(obstacle["max"])
        )

        excluded_faces = excluded_faces_by_obstacle.setdefault(
            obstacle_key,
            set()
        )

        _, face_used = move_around_obstacle(
            current_start[:3],
            end_pose[:3],
            obstacle,
            raw_target_pose,
            speed,
            acceleration,
            excluded_faces = excluded_faces
        )

        if face_used is not None:
            excluded_faces.add(face_used)

        current_start = current_pose_mm()

        print(f"Path Still Blocked After {max_attempts} Avoidance Attempts")
        return False

# Motion Routines
def bowing_segment(
        start_pose,
        end_pose,
        start_joints,
        end_joints,
        halt=False,
        rosin = False,
        task_frame = None
    ):
    if halt:
        stop()
        sys.exit()

    start_pose = np.asarray(as_list(start_pose), dtype = float)
    end_pose = np.asarray(as_list(end_pose), dtype = float)

    if start_pose.shape != (6,):
        raise ValueError("Starting Pose Must Contain 6 Values")
    if end_pose.shape != (6,):
        raise ValueError("Ending Pose Must Contain 6 Values")

    if config.simulation:
        current_rdk_pose = robot.Pose()

        target_rdk_pose = Mat(current_rdk_pose)
        target_rdk_pose.setPos([
            end_pose[0],
            end_pose[1],
            end_pose[2]
        ])

        robot.setSpeed(
            speed_linear = arm_config.bow_speed * 1000,
            accel_linear = arm_config.bow_acceleration * 1000
        )

        robot.MoveL(target_rdk_pose)

        return

    ur_target_pose = end_pose.copy()
    ur_target_pose[:3] /= 1000.0
    ur_target_pose[3:6] = np.deg2rad(ur_target_pose[3:6])

    if not arm_config.useForce:
        print("\nForce Mode OFF")
        print("Bowing Without Force Control")
        
        script = (
            f"movel("
            f" {format_pose(ur_target_pose)},"
            f"a = {arm_config.bow_acceleration}, "
            f"v = {arm_config.bow_speed}"
            f")"
        )

        send_urscript(script, wait = 0.001)
        wait_pose(
            ur_target_pose
        )

        return

    if task_frame is None:
        raise ValueError(
            "Task Frame Must Be Generated Before Bowing"
        )

    if rosin:
        selection_vector = arm_config.rosin_selection_vector
        wrench = arm_config.rosin_wrench
        limits = arm_config.rosin_limits
        frog_pose = np.asarray(
            arm_config.rosin_position["frog"],
            dtype = float
        )
        tip_pose = np.asarray(
            arm_config.rosin_position["tip"],
            dtype = float
        )

    else:
        selection_vector = arm_config.selection_vector
        wrench = arm_config.wrench
        limits = arm_config.limits
        frog_pose = np.asarray(
            arm_config.data["string_paths"]
            [arm_config.current_string]["frog"],
            dtype=float
        )

        tip_pose = np.asarray(
            arm_config.data["string_paths"]
            [arm_config.current_string]["tip"],
            dtype=float
        )

    distance = distance_from_frog(frog_pose, tip_pose)

    force_magnitude = scale_force_with_distance(
        desired_force = arm_config.bow_force,
        distance_from_frog = distance,
        force_constant = arm_config.force_constant
    )

    force_magnitude = np.clip(
        force_magnitude,
        -arm_config.max_force,
        arm_config.max_force
    )

    force_z = -force_magnitude

    force_wrench = list(as_list(wrench))
    force_wrench[0] = 0.0
    force_wrench[1] = 0.0
    force_wrench[2] = force_z
    force_wrench[3] = 0.0
    force_wrench[4] = 0.0
    force_wrench[5] = 0.0

    ur_task_frame = np.asarray(task_frame, dtype = float).copy()
    ur_task_frame[:3] /= 1000.0
    ur_task_frame[3:6] = np.deg2rad(ur_task_frame[3:6])

    bow_vector = tip_pose[:3] - frog_pose[:3]
    bow_length = np.linalg.norm(bow_vector)

    if bow_length < 1e-9:
        raise ValueError(
            "Frog and Tip Positions are Identical"
        )

    bow_direction = bow_vector / bow_length

    frog_x = frog_pose[0] / 1000.0
    frog_y = frog_pose[1] / 1000.0
    frog_z = frog_pose[2] / 1000.0

    bow_dir_x = bow_direction[0]
    bow_dir_y = bow_direction[1]
    bow_dir_z = bow_direction[2]

    bow_length_m = bow_length / 1000.0

    limits = list(as_list(limits))
    limits[2] = arm_config.force_z_speed_limit
  
    print("\nBowing")

    script = f"""
def bowing_segment():
    force_mode_set_gain_scaling({arm_config.force_gain_scaling})
    force_mode_set_damping({arm_config.force_damping})

    thread force_controller():

        while True:
            actual = get_actual_tcp_pose()

            frog_dx = actual[0] - {frog_x:.10f}
            frog_dy = actual[1] - {frog_y:.10f}
            frog_dz = actual[2] - {frog_z:.10f}

            distance = (
                frog_dx * {bow_dir_x:.10f}
                + frog_dy * {bow_dir_y:.10f}
                + frog_dz * {bow_dir_z:.10f}
            )

            if distance < 0.0:
                distance = 0.0
            end

            if distance > {bow_length_m:.10f}:
                distance = {bow_length_m:.10f}
            end

            force_magnitude = (
                {arm_config.bow_force:.10f}
                + {arm_config.force_constant:.10f} * distance
            )

            if force_magnitude < 0.0:
                force_magnitude = 0.0
            end


            if force_magnitude > {arm_config.max_force:.10f}:
                force_magnitude = {arm_config.max_force:.10f}
            end

            commanded_force = -force_magnitude

            force_mode(
                {format_pose(ur_task_frame)},
                {format_vector(selection_vector)},
                [0, 0, commanded_force, 0, 0, 0],
                {arm_config.force_type},
                {format_vector(limits)}
            )

            sync()

        end
    end

    global force_handler = run force_controller()
    sleep(0.05)

    movel(
        {format_pose(ur_target_pose)},
        a={arm_config.bow_acceleration},
        v={arm_config.bow_speed}
    )

    kill force_handler
    end_force_mode()

end

bowing_segment()
"""


    # script = f"""
    # force_mode(
    #     {format_pose(ur_task_frame)},
    #     {format_vector(selection_vector)},
    #     {format_vector(force_wrench)},
    #     {arm_config.force_type},
    #     {format_vector(limits)}
    # )

    # movel(
    #     {format_pose(ur_target_pose)},
    #     a = {arm_config.bow_acceleration},
    #     v = {arm_config.bow_speed}
    # )

    # end_force_mode()
    # """

    send_urscript(
        script,
        wait = 0.0
    )

    if not wait_pose(
        ur_target_pose,
        tol = 0.01,
        timeout = 30.0, 
        task_frame = ur_task_frame,
        selection_vector = selection_vector
    ):
        final_pose = np.asarray(getActualTCPPose(), dtype = float)
        final_error = np.linalg.norm(final_pose[:3] - ur_target_pose[:3])

        raise RuntimeError(
            f"Bow Motion Didn't Reach Target "
            f"Final Error: {final_error * 1000.0:.2f} mm"
        )

    print("Segment Complete")
    
def getRobot():
    if config.simulation:
        return robot
    return None