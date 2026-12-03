import sys
from pathlib import Path

project_path = Path(__file__).resolve().parent
sys.path.insert(0, str(project_path))

import config
import arm_control.arm_config as arm_config

# Program Parameters
config.simulation = False   # True = RoboDK, False = Real UR7e
config.setup = False         # True = Get Coordinates, False = Run Program
config.keyboard = False     # True = Keyboard Jogging

config.beep = True                    # Audio Cue for Each Step
config.monitorForce = True           
config.avoidObstacles = False         # In Progress

arm_config.useForce = False

arm_config.bowing_cycles = 1     # Number of Up, Down Bows Before Bowing Completion
arm_config.rosin_cycles = 1      # Number of Up, Down Bows Before Rosin Completion

# Naive Bowing
config.simple = True        
config.data_collection = True
arm_config.data_collection_cycles = 1            # How Many Trials Per Test Condition

# Manual Calibration for Simple Program
arm_config.tcp_y_offset_mm = 0.0                    # Offset Along the Length of Violin (Distance from Bridge)

arm_config.tcp_z_offset_mm_by_string = {            # Offset Towards the String 
    "G": 0.0,
    "D": 0.0,
    "A": 2.0,
    "E": 2.0,
}

arm_config.bow_roll_deg = 0.0                        # Change Bow Hair Contact Area

arm_config.stroke_pitch_deg_by_string = {            # Accounts for Uneven Frog/Tip Forces
    "G": 0.0,
    "D": 0.0,
    "A": 1.0,
    "E": 1.0,
}

arm_config.stroke_axis = "x"
arm_config.stroke_direction = 1.0
arm_config.bow_speed = 0.1
arm_config.bow_acceleration = 0.2
arm_config.simple_approach_speed = 0.04
arm_config.simple_approach_acceleration = 0.05

# Simple Data Collection Independent Variables
arm_config.data_collection_y_offsets_mm = [      # Distance From Bridge
    -10.0 + arm_config.tcp_y_offset_mm,
    0.0 + arm_config.tcp_y_offset_mm,
    10.0 + arm_config.tcp_y_offset_mm
]

arm_config.data_collection_velocities_m_s = [    # Bowing Velocities
    0.02,
    0.03,
    0.04,
    0.05
]



# PID Settings for Main Program
arm_config.manual_force_pid = {
    "speed_mm_s": 1.0,
    "tolerance": 0.1,
    "control_period": 0.02,
    "max_adjustment_mm": 3.0,
    "acceleration": 0.05,

    "kp": 0.001,
    "ki": 0.00005,
    "kd": 0.0001,

    "integral_limit": 5.0,
    "derivative_filter_alpha": 0.2,
    "force_direction": -1.0
}

# Run Program
print("Python Program Started")
print("Connecting to Robot...")

if config.keyboard:
    import arm_control.keyboard_control
    sys.exit()

if config.setup:
    print("\nStarting Calibration...")
    import arm_control.calibration
    sys.exit()

else:
    import arm_control.robot_interface_new as robot
    if config.simulation:
        print("Simulation Mode: ", robot.isConnected())
    else:
        print("RTDE Connected: ", robot.isConnected())
    print("\nStarting Main Program")
    if config.simple:
        print("\nStarting Simple Bowing Program")
        arm_config.useForce = False
        import arm_control.main_simple
    else:
        print("\nStarting Main Program")
        import arm_control.main



