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
# user.beep()
# user.wait_for_enter("Move to Home")

# robot.moveJ_safe(
#     arm_config.home_joints,
#     arm_config.joint_speed,
#     arm_config.joint_acceleration,
#     arm_config.home_position
# )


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

    try:
        tcp_z_offset_mm = float(
            arm_config.tcp_z_offset_mm_by_string[current_string]
        )
        stroke_pitch_deg = float(
            arm_config.stroke_pitch_deg_by_string[current_string]
        )
        bow_roll_deg = float(arm_config.bow_roll_deg)
    except KeyError as exc:
        raise ValueError(
            f"Missing simple-bowing setting for string {current_string}: {exc}"
        ) from exc

    bow_name = user.safe_input(
        "Enter the Bow ID: "
    ).strip()

    while not bow_name:
        print("Bow ID Can't Be Blank")
        bow_name = user.safe_input(
            "Enter the Bow ID: "
        ).strip()

    safe_bow_name = re.sub(
        r"[^A-Za-z0-9_-]+", "_", bow_name
    ).lower()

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
    accelerations_m_s2 = list(
        arm_config.data_collection_accelerations_m_s2
    )

    target_velocity_m_s = float(
        arm_config.data_collection_target_velocity_m_s
    )

    repetitions = int(
        arm_config.data_collection_cycles
    )


    if not y_offsets_mm:
        raise ValueError(
            "data_collection_y_offsets_mm cannot be empty"
        )

    if not accelerations_m_s2:
        raise ValueError(
            "data_collection_velocities_m_s cannot be empty"
        )

    if target_velocity_m_s <= 0:
        raise ValueError(
            "data_collection_target_velocity_m_s must be positive"
        )

    if repetitions <= 0:
        raise ValueError(
            "data_collection_cycles must be positive"
        )


    total_conditions = (
        len(y_offsets_mm) * len(accelerations_m_s2)
    )
    trial_index = 0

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
    stroke_length_mm = float(arm_config.stroke_length_mm)
    stroke_axis = arm_config.stroke_axis
    stroke_direction = float(arm_config.stroke_direction)

    base_tcp_y_offset_mm = float(
        getattr(arm_config, "tcp_y_offset_mm", 0.0)
    )

    tcp_z_offset_mm = float(
        arm_config.tcp_z_offset_mm_by_string[current_string]
    )
    stroke_pitch_deg = float(
        arm_config.stroke_pitch_deg_by_string[current_string]
    )
    bow_roll_deg = float(arm_config.bow_roll_deg)

    # Use the first sweep Y offset for the initial approach.
    initial_sweep_y_offset_mm = float(y_offsets_mm[0])
    initial_y_offset_mm = (
        base_tcp_y_offset_mm + initial_sweep_y_offset_mm)
    initial_z_correction_mm = (
        robot.interpolate_data_collection_z_correction(
            initial_sweep_y_offset_mm,
            arm_config.data_collection_z_correction_by_y_mm
        )
    )

    initial_effective_z_offset_mm = (
        tcp_z_offset_mm + initial_z_correction_mm
    )

    initial_poses = robot.make_simple_bow_poses(
        frog_pose=frog_pose,
        stroke_length_mm=stroke_length_mm,
        stroke_axis=stroke_axis,
        stroke_direction=stroke_direction,
        tcp_y_offset_mm=initial_y_offset_mm,
        z_offset_mm=initial_effective_z_offset_mm,
        pitch_deg=stroke_pitch_deg,
        bow_roll_deg=bow_roll_deg
    )
 
    user.beep()
    user.wait_for_enter(
        "Data-collection sweep is ready. "
        "Check the robot and violin, then press Enter once to begin all trials."
    )


    at_frog_contact = True


    # Each combination gets one separate CSV file.
    for repetition in range(1, repetitions + 1):
        print(
            f"\n=== DATA-COLLECTION SWEEP "
            F"{repetition}/{repetitions} ==="
        )

        for y_offset_mm in y_offsets_mm:
            for acceleration_m_s2 in accelerations_m_s2:
                trial_index += 1
                y_offset_mm = float(y_offset_mm)
                trial_y_offset_mm = (
                    base_tcp_y_offset_mm + y_offset_mm
                )
                trial_z_correction_mm = (
                    robot.interpolate_data_collection_z_correction(
                        y_offset_mm,
                        arm_config.data_collection_z_correction_by_y_mm
                    )
                )

                trial_effective_z_offset_mm = (
                    tcp_z_offset_mm + trial_z_correction_mm
                )
                acceleration_m_s2 = float(acceleration_m_s2)

                if acceleration_m_s2 <= 0:
                    raise ValueError(
                        "Every data-collection velocity must be positive"
                    )
                

                print("\n" + "=" * 72)
                print(
                    f"Condition {trial_index}/{total_conditions * repetitions} | "
                    f"string={current_string} | "
                    f"Y offset={y_offset_mm:.2f} mm | "
                    f"acceleration={acceleration_m_s2:.3f} m/s^2 | "
                    f"target speed={target_velocity_m_s:.3f} m/s | "
                    f"repetition={repetition}/{repetitions}"
                )
                print("=" * 72, flush=True)

                poses = robot.make_simple_bow_poses(
                    frog_pose=frog_pose,
                    stroke_length_mm=stroke_length_mm,
                    stroke_axis=stroke_axis,
                    stroke_direction=stroke_direction,
                    tcp_y_offset_mm=trial_y_offset_mm,
                    z_offset_mm=trial_effective_z_offset_mm,
                    pitch_deg=stroke_pitch_deg,
                    bow_roll_deg=bow_roll_deg
                )

                frog_pose_trial = np.asarray(
                    poses["frog"],
                    dtype=float
                )
                tip_pose_trial = np.asarray(
                    poses["tip"],
                    dtype=float
                )

                # Create one file per stroke direction.
                timestamp = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )

                y_label = (
                    f"{y_offset_mm:+.1f}"
                    .replace("+", "p")
                    .replace("-", "m")
                    .replace(".", "p")
                )

                acceleration_label = (
                    f"{acceleration_m_s2:.3f}"
                    .replace(".", "p")
                )

                for direction, start_pose, end_pose in (
                    ("frog_to_tip", frog_pose_trial, tip_pose_trial),
                    ("tip_to_frog", tip_pose_trial, frog_pose_trial),
                ):
                    timestamp = datetime.now().strftime(
                        "%Y%m%d_%H%M%S_%f"
                    )

                    csv_path = output_directory / (
                        f"{safe_bow_name}_"
                        f"{safe_string}_"
                        f"y_{y_label}mm_"
                        f"a_{acceleration_label}mps2_"
                        f"{direction}_"
                        f"{timestamp}.csv"
                    )

                    metadata = {
                        "string": current_string,
                        "trial_index": trial_index,
                        "data_collection_repetition": repetition,
                        "direction": direction,
                        "tcp_y_offset_mm": trial_y_offset_mm,
                        "data_collection_sweep_y_offset_mm": y_offset_mm,
                        "target_bow_velocity_m_s": target_velocity_m_s,
                        "commanded_bow_acceleration_m_s2": acceleration_m_s2,
                        "stroke_length_mm": arm_config.stroke_length_mm,
                        "stroke_axis": arm_config.stroke_axis,
                        "stroke_direction": arm_config.stroke_direction,
                        "stroke_pitch_deg": stroke_pitch_deg,
                        "tcp_z_offset_mm": tcp_z_offset_mm,
                        "data_collection_z_correction_mm": trial_z_correction_mm,
                        "effective_tcp_z_offset_mm": trial_effective_z_offset_mm,
                        "bow_roll_deg": arm_config.bow_roll_deg,
                        "bow_id": bow_name
                    }

                    print(
                        f"\nCondition {trial_index}: {direction} | "
                        f"Y offset={y_offset_mm:.1f} mm | "
                        f"acceleration={acceleration_m_s2:.3f} m/s^2 | "
                        f"target speed={target_velocity_m_s:.3f} m/s",
                        flush=True
                    )

                    robot.run_data_collection_stroke(
                        start_pose=start_pose,
                        end_pose=end_pose,
                        csv_path=csv_path,
                        metadata=metadata,
                        target_velocity_m_s=target_velocity_m_s,
                        acceleration_m_s2=acceleration_m_s2,
                        lift_mm=arm_config.data_collection_lift_mm,
                        neutral_dwell_s=(
                            arm_config.data_collection_neutral_dwell_s
                        ),
                        approach_speed=arm_config.simple_approach_speed,
                        approach_acceleration=(
                            arm_config.simple_approach_acceleration
                        )
                    )

                    at_frog_contact = direction == "tip_to_frog"

    # After the complete sweep, lift clear and return to hover/home.

    robot.moveJ_safe(
        cal["violin_hover_joints"],
        arm_config.joint_speed,
        arm_config.joint_acceleration,
        cal["violin_hover_position"]
    )

    print(
        f"\nData collection complete: "
        f"{trial_index * 2} directional-stroke CSV files saved in:\n"
        f"{output_directory}"
    )

    robot.moveJ(
        arm_config.home_joints,
        arm_config.joint_speed,
        arm_config.joint_acceleration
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