"""
Stationary end-effector force test.

Run from the program_main directory:
    python sensing/test_stationary_force.py

This script reads RTDE force and TCP pose only. It does not command motion,
start force mode, or call an RTDE control interface.
"""

import json
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


# ---------------------------------------------------------------------------
# Project paths and settings
# ---------------------------------------------------------------------------

# This file is in program_main/sensing; its parent is program_main.
PROGRAM_MAIN_PATH = Path(__file__).resolve().parent.parent

# The live viewer is in the same folder as this test script.
FORCE_VIEWER_PATH = Path(__file__).resolve().parent.parent /"sensing"/ "force_viewer.py"

# Request the e-Series RTDE maximum rate. Actual throughput may be lower.
SAMPLE_RATE_HZ = 500.0

# Leave False to show the measured force as reported after TCP-frame
# conversion. Enable only if the robot starts unloaded and you want to
# subtract the average initial reading from subsequent samples.
TARE_AT_START = False

# If taring is enabled, collect this many seconds of baseline samples.
TARE_DURATION_SECONDS = 1.0


# ---------------------------------------------------------------------------
# Add project folder and read robot IP configuration
# ---------------------------------------------------------------------------

sys.path.insert(0, str(PROGRAM_MAIN_PATH))

import config  # noqa: E402


# Force this test to use the real robot's RTDE receive connection.
config.simulation = False


class ForceViewerStream:
    """Queue samples to a separate force_viewer.py process."""

    def __init__(self, viewer_path):
        if not viewer_path.exists():
            raise FileNotFoundError(
                f"Force viewer not found: {viewer_path}"
            )

        # Start a new viewer process with an empty plot for this test run.
        self.process = subprocess.Popen(
            [sys.executable, "-u", str(viewer_path)],
            stdin=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1
        )

        # The queue keeps graph communication separate from RTDE sampling.
        self.samples = queue.Queue()
        self.closed = False

        # This worker forwards queued samples to the viewer.
        self.writer_thread = threading.Thread(
            target=self._write_samples,
            name="stationary-force-viewer-writer",
            daemon=True
        )
        self.writer_thread.start()

    def _write_samples(self):
        """Send queued JSON records to the viewer."""
        try:
            while True:
                message = self.samples.get()

                # None marks the end of this test recording.
                if message is None:
                    if self.process.poll() is None:
                        self.process.stdin.write(
                            json.dumps({"type": "finish"}) + "\n"
                        )
                        self.process.stdin.flush()
                        self.process.stdin.close()
                    return

                # Stop writing if the user closed the viewer window.
                if self.process.poll() is not None:
                    return

                self.process.stdin.write(
                    json.dumps(message) + "\n"
                )
                self.process.stdin.flush()

        except (BrokenPipeError, OSError, ValueError) as exc:
            print(
                f"Force viewer stopped receiving data: {exc}",
                flush=True
            )

    def add_sample(self, elapsed_s, force_tcp, tcp_speed_m_s):
        """Queue a force and speed reading for plotting."""
        if self.closed or self.process.poll() is not None:
            return

        force_tcp = np.asarray(force_tcp, dtype=float).flatten()
        tcp_speed_m_s = float(tcp_speed_m_s)

        if force_tcp.size < 3:
            return

        values = [
            float(elapsed_s),
            float(force_tcp[0]),
            float(force_tcp[1]),
            float(force_tcp[2]),
            tcp_speed_m_s
        ]

        if not np.all(np.isfinite(values)):
            return

        self.samples.put({
            "type": "sample",
            "time": values[0],
            "fx": values[1],
            "fy": values[2],
            "fz": values[3],
            "tcp_speed_m_s": values[4],
        })

    def finish(self):
        """Finish recording and leave the viewer open for save/discard."""
        if self.closed:
            return

        self.closed = True
        self.samples.put(None)
        self.writer_thread.join(timeout=3.0)


def read_tcp_sample(rtde_receive):
    """Read RTDE data and express force/linear velocity in the TCP frame."""
    tcp_pose = np.asarray(
        rtde_receive.getActualTCPPose(),
        dtype=float
    ).flatten()

    tcp_force = np.asarray(
        rtde_receive.getActualTCPForce(),
        dtype=float
    ).flatten()

    tcp_speed = np.asarray(
        rtde_receive.getActualTCPSpeed(),
        dtype=float
    ).flatten()

    if tcp_pose.size < 6 or tcp_force.size < 3 or tcp_speed.size < 3:
        raise RuntimeError(
            "RTDE returned an incomplete TCP pose, force, or speed sample"
        )

    # Convert the TCP orientation rotation vector into a rotation matrix.
    tcp_rotation = Rotation.from_rotvec(
        tcp_pose[3:6]
    ).as_matrix()

    # Transform the measured linear force and velocity to current TCP axes.
    force_in_tcp_frame = tcp_rotation.T @ tcp_force[:3]
    speed_in_tcp_frame = tcp_rotation.T @ tcp_speed[:3]

    # Plot the magnitude of linear TCP velocity as the viewer's fourth line.
    tcp_speed_magnitude = float(
        np.linalg.norm(speed_in_tcp_frame)
    )

    return force_in_tcp_frame, tcp_speed_magnitude


def collect_tare_offset(rtde_receive):
    """Optionally estimate force baseline while the TCP is unloaded."""
    sample_count = max(
        1,
        int(SAMPLE_RATE_HZ * TARE_DURATION_SECONDS)
    )

    samples = []

    print(
        f"Collecting unloaded force baseline for "
        f"{TARE_DURATION_SECONDS:.1f} seconds..."
    )

    for _ in range(sample_count):
        force_tcp, _ = read_tcp_sample(rtde_receive)
        samples.append(force_tcp)
        time.sleep(1.0 / SAMPLE_RATE_HZ)

    return np.mean(np.asarray(samples), axis=0)


def main():
    """Connect, display live stationary force data, and clean up on stop."""
    if not FORCE_VIEWER_PATH.exists():
        raise FileNotFoundError(
            f"Force viewer not found: {FORCE_VIEWER_PATH}"
        )

    from rtde_receive import RTDEReceiveInterface

    # Prompt before connecting/recording; do not move the robot.
    input(
        "Place the robot stationary in the desired test condition, "
        "then press ENTER to begin force plotting. "
        "Stop the test with Ctrl+C.\n"
    )

    # Connect only the RTDE receive interface; no motion-control interface.
    rtde_receive = RTDEReceiveInterface(
        config.host_ip,
        SAMPLE_RATE_HZ
    )

    if not rtde_receive.isConnected():
        raise RuntimeError(
            f"Could not connect to RTDE at {config.host_ip}"
        )

    # By default, don't subtract an initial reading. Enable tare only if
    # you want to establish a baseline with the TCP unloaded.
    tare_offset_tcp = np.zeros(3)

    if TARE_AT_START:
        tare_offset_tcp = collect_tare_offset(rtde_receive)

    viewer = ForceViewerStream(FORCE_VIEWER_PATH)

    start_time = time.monotonic()
    sample_period = 1.0 / SAMPLE_RATE_HZ
    next_sample_time = start_time
    sample_count = 0

    print(
        f"Reading stationary TCP force at a requested "
        f"{SAMPLE_RATE_HZ:.1f} Hz."
    )
    print(
        "No robot motion commands are sent. Press Ctrl+C to finish "
        "and reveal the viewer's save/discard controls."
    )

    try:
        while True:
            force_tcp, tcp_speed_m_s = read_tcp_sample(rtde_receive)

            # Apply optional software baseline correction.
            force_tcp = force_tcp - tare_offset_tcp

            elapsed_s = time.monotonic() - start_time

            # Send the sample to the live viewer; don't flood the terminal.
            viewer.add_sample(
                elapsed_s,
                force_tcp,
                tcp_speed_m_s
            )
            sample_count += 1

            # Pace polling at the requested rate.
            next_sample_time += sample_period
            remaining_s = next_sample_time - time.monotonic()

            if remaining_s > 0:
                time.sleep(remaining_s)
            else:
                # Don't busy-loop to catch up if the host falls behind.
                next_sample_time = time.monotonic()

    except KeyboardInterrupt:
        print("\nStationary force test stopped.")

    finally:
        duration_s = max(time.monotonic() - start_time, 1e-9)
        average_rate_hz = sample_count / duration_s

        # Finish the recording so the viewer enables its save/discard options.
        viewer.finish()

        try:
            rtde_receive.disconnect()
        except Exception:
            pass

        print(
            f"Collected {sample_count} samples in {duration_s:.2f} seconds "
            f"({average_rate_hz:.1f} samples/s average)."
        )


if __name__ == "__main__":
    main()