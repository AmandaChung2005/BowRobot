import re
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

import config
import arm_control.arm_config as arm_config
import arm_control.robot_interface_new as robot
import arm_control.user_interface as user


cal = arm_config.data

arm_config.useForce = False

user.start_interface()
print("Simple Bowing Program Started")


# This project's current remote-control check has been unreliable.
# Verify Remote Control mode on the penfdant before proceeding.
print(
    "\nConfirm PolyScope is in Remote Control mode "
    "before allowing robot motion."
)


# Move to the calibrated home position.
user.beep()
user.wait_for_enter("Move to Home")

robot.moveJ_safe(
    arm_config.home_joints,
    arm_config.joint_speed,
    arm_config.joint_acceleration,
    arm_config.home_position
)


# Move to violin hover before selecting the string.
user.beep()
user.wait_for_enter("Move Above String")

moved_to_hover = robot.moveJ_safe(
    cal["violin_hover_joints"],
    arm_config.joint_speed,
    arm_config.joint_acceleration,
    cal["violin_hover_position"]
)

if moved_to_hover is False:
    raise RuntimeError(
        "Could not safely reach the violin hover position"
    )


if getattr(config, "data_collection", False):
    # Data collection is only available on the real robot.
    if config.simulation:
        raise RuntimeError(
            "Data collection requires the real robot"
        )

    current_string = user.select_string()

    if current_string is None:
        print("Data collection cancelled")
        sys.exit()

    current_string = current_string.upper()
    arm_config.current_string = current_string

    # This simple path uses the frog calibration only. It does not read
    # the calibrated tip pose or tip joints.
    frog_pose = np.asarray(
        cal["string_paths"][current_string]["frog"],
        dtype=float
    ).flatten()

    if frog_pose.shape != (6,) or not np.all(np.isfinite(frog_pose)):
        raise ValueError(
            f"The {current_string} string needs a valid frog calibration"
        )

    y_offsets_mm = list(
        arm_config.data_collection_y_offsets_mm
    )
    velocities_m_s = list(
        arm_config.data_collection_velocities_m_s
    )
    cycles = int(arm_config.data_collection_cycles)

    if not y_offsets_mm:
        raise ValueError(
            "data_collection_y_offsets_mm cannot be empty"
        )

    if not velocities_m_s:
        raise ValueError(
            "data_collection_velocities_m_s cannot be empty"
        )

    if cycles <= 0:
        raise ValueError(
            "data_collection_cycles must be positive"
        )

    output_directory = (
        Path(__file__).resolve().parent.parent
        / "sensing"
        / "simple_data"
    )
    output_directory.mkdir(parents=True, exist_ok=True)

    safe_string = re.sub(
        r"[^A-Za-z0-9_-]+",
        "_",
        current_string
    )

    # Read per-string settings once for this selected string.
    z_offset_mm = float(
        arm_config.tcp_z_offset_mm_by_string[current_string]
    )
    pitch_deg = float(
        arm_config.stroke_pitch_deg_by_string[current_string]
    )
    bow_roll_deg = float(arm_config.bow_roll_deg)

    data_collection_cycles = int(arm_config.data_collection_cycles)
    bowing_cycles = int(arm_config.bowing_cycles)

    if data_collection_cycles <= 0:
        raise ValueError(
            "data_collection_cycles must be positive"
        )

    if bowing_cycles <= 0:
        raise ValueError(
            "bowing_cycles must be positive"
        )

    total_trials = (
        len(y_offsets_mm)
        * len(velocities_m_s)
        * data_collection_cycles
    )

    user.beep()
    user.wait_for_enter(
        "Data-collection sweep is ready. "
        "Check the robot and violin, then press Enter once to begin all trials."
    )


    trial_index = 0
    start_from_approach = False

    # Each combination gets one separate CSV file.
    for repetition in range(1, data_collection_cycles + 1):
        print(
            f"\n=== DATA-COLLECTION SWEEP "
            F"{repetition}/{data_collection_cycles} ==="
        )

        for y_offset_mm in y_offsets_mm:
            for velocity_m_s in velocities_m_s:
                trial_index += 1
                y_offset_mm = float(y_offset_mm)
                velocity_m_s = float(velocity_m_s)

                if velocity_m_s <= 0:
                    raise ValueError(
                        "Every data-collection velocity must be positive"
                    )

                # Make a unique filename for the trial.
                timestamp = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )
                y_label = (
                    f"{y_offset_mm:+.1f}"
                    .replace("+", "p")
                    .replace("-", "n")
                    .replace(".", "p")
                )
                speed_label = f"{velocity_m_s:.4f}".replace(".", "p")

                csv_path = output_directory / (
                    f"{safe_string}_"
                    f"y_{y_label}mm_"
                    f"v_{speed_label}mps_"
                    f"{timestamp}.csv"
                )

                # Build this trial's path using frog calibration and the run.py
                # offsets, string-specific pitch/Z correction, and roll setting.
                trial_poses = robot.make_simple_bow_poses(
                    frog_pose=frog_pose,
                    stroke_length_mm=arm_config.stroke_length_mm,
                    stroke_axis=arm_config.stroke_axis,
                    stroke_direction=arm_config.stroke_direction,
                    tcp_y_offset_mm=y_offset_mm,
                    z_offset_mm=z_offset_mm,
                    pitch_deg=pitch_deg,
                    bow_roll_deg=bow_roll_deg
                )


                # Each data trial starts at frog and goes out to derived tip,
                # then returns to frog.
                trial_path = robot.make_simple_bow_path(
                    bow_poses=trial_poses,
                    start_pos="frog"
                )

                print("\n" + "=" * 70)
                print(f"Data collection trial {trial_index}")
                print(f"String: {current_string}")
                print(f"TCP-local Y offset: {y_offset_mm:.2f} mm")
                print(f"Bow speed: {velocity_m_s:.4f} m/s")
                print(f"Bow roll: {bow_roll_deg:+.2f} degrees")
                print(f"Cycles: {cycles}")
                print(f"CSV: {csv_path}")
                print("=" * 70, flush=True)

                approach_pose = robot.run_simple_bow_trial(
                    bow_path=trial_path,
                    hover_pose=cal["violin_hover_position"],
                    approach_height_mm=arm_config.approach_height_mm,
                    approach_speed=arm_config.simple_approach_speed,
                    approach_acceleration=(
                        arm_config.simple_approach_acceleration
                    ),
                    bow_speed=velocity_m_s,
                    bow_acceleration=arm_config.bow_acceleration,
                    cycles=cycles,
                    csv_path=csv_path,
                    csv_metadata={
                        "string": current_string,
                        "trial_index": trial_index,
                        "tcp_y_offset_mm": y_offset_mm,
                        "commanded_bow_speed_m_s": velocity_m_s,
                        "cycle_count": cycles,
                        "stroke_length_mm": arm_config.stroke_length_mm,
                        "stroke_axis": arm_config.stroke_axis,
                        "stroke_direction": arm_config.stroke_direction,
                        "stroke_pitch_deg": pitch_deg,
                        "tcp_z_offset_mm": z_offset_mm,
                        "bow_roll_deg": bow_roll_deg,
                    },
                    autonomous=True,
                    start_from_approach = (trial_index > 1),
                    return_to_hover = False
                )

                start_from_approach = True

    robot.moveJ(
        arm_config.home_joints,
        arm_config.joint_speed,
        arm_config.joint_acceleration
    )

    print(
        f"\nData collection complete: {total_trials} CSV files saved in:\n"
        f"{output_directory}"
    )

    robot.stop()
    sys.exit()


# ---------------------------------------------------------------------------
# Normal simple-bowing workflow
# ---------------------------------------------------------------------------
while True:
    current_string = user.select_string()

    if current_string is None:
        continue

    current_string = current_string.upper()
    arm_config.current_string = current_string

    # Preserve the existing start position and direction menus.
    while True:
        start_pos = user.select_start_position()

        if start_pos is None:
            break

        start_dir = None

        if start_pos == "middle":
            start_dir = user.select_start_direction()

            if start_dir is None:
                continue

        break

    if start_pos is None:
        continue

    frog_pose = np.asarray(
        cal["string_paths"][current_string]["frog"],
        dtype=float
    ).flatten()

    if frog_pose.shape != (6,) or not np.all(np.isfinite(frog_pose)):
        print(
            f"The {current_string} string needs a valid frog calibration"
        )
        continue

    # Apply per-string Z correction and pitch, plus the global roll setting.
    bow_poses = robot.make_simple_bow_poses(
        frog_pose=frog_pose,
        stroke_length_mm=arm_config.stroke_length_mm,
        stroke_axis=arm_config.stroke_axis,
        stroke_direction=arm_config.stroke_direction,
        tcp_y_offset_mm=arm_config.tcp_y_offset_mm,
        z_offset_mm=arm_config.tcp_z_offset_mm_by_string[current_string],
        pitch_deg=arm_config.stroke_pitch_deg_by_string[current_string],
        bow_roll_deg=arm_config.bow_roll_deg
    )

    bow_path = robot.make_simple_bow_path(
        bow_poses=bow_poses,
        start_pos=start_pos,
        start_dir=start_dir
    )

    print("\n=== SIMPLE BOW PATH ===")
    print(f"String: {current_string}")
    print(f"Start position: {start_pos}")
    if start_dir is not None:
        print(f"Start direction: {start_dir}")
    print(f"Cycles: {arm_config.bowing_cycles}")
    print(f"Stroke length: {arm_config.stroke_length_mm:.2f} mm")
    print(f"Stroke axis: TCP-local {arm_config.stroke_axis.upper()}")
    print(f"Stroke direction: {arm_config.stroke_direction:+.0f}")
    print(f"TCP-local Y offset: {arm_config.tcp_y_offset_mm:.2f} mm")
    print(
        "TCP-local Z correction: "
        f"{arm_config.tcp_z_offset_mm_by_string[current_string]:.2f} mm"
    )
    print(
        "Stroke pitch: "
        f"{arm_config.stroke_pitch_deg_by_string[current_string]:.2f} deg"
    )
    print(f"Bow roll: {arm_config.bow_roll_deg:+.2f} deg")

    for index, pose in enumerate(bow_path):
        print(
            f"Point {index}: "
            f"X={pose[0]:.2f}, "
            f"Y={pose[1]:.2f}, "
            f"Z={pose[2]:.2f}"
        )

    robot.run_simple_bow_trial(
        bow_path=bow_path,
        hover_pose=cal["violin_hover_position"],
        approach_height_mm=arm_config.approach_height_mm,
        approach_speed=arm_config.simple_approach_speed,
        approach_acceleration=arm_config.simple_approach_acceleration,
        bow_speed=arm_config.bow_speed,
        bow_acceleration=arm_config.bow_acceleration,
        cycles=arm_config.bowing_cycles
    )

    if not user.yes_no("\nAnother Task (y/n)? "):
        user.beep()
        user.wait_for_enter("Return Home")

        robot.moveJ(
            arm_config.home_joints,
            arm_config.joint_speed,
            arm_config.joint_acceleration
        )

        if arm_config.bow_loaded:
            if user.yes_no("\nUnload Bow (y/n)?"):
                robot.moveJ(
                    arm_config.load_joints,
                    arm_config.joint_speed,
                    arm_config.joint_acceleration
                )
                arm_config.save_bow_loaded(False)

        print("\nSimple Bowing Program Complete")
        robot.stop()
        sys.exit()