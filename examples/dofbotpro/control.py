#!/usr/bin/env python
"""Example program for controlling DOFBOT Pro robot programmatically.

This script provides two ways to control the robot:
1. Using the LeRobot framework (recommended for learning/imitation learning)
2. Direct I2C control via the dofbotpro library (simpler, lower-level)

Torque Control:
    Torque must be enabled for the robot to move. The robot becomes "compliant"
    (can be moved by hand) when torque is disabled. This is useful for:
    - Calibration
    - Teaching/recording demonstrations
    - Safety when not actively controlling the robot
    
    In direct control mode, use:
        dofbot.enable_torque(True)   # Enable torque (robot holds position)
        dofbot.enable_torque(False)  # Disable torque (robot is compliant)
        dofbot.get_torque()          # Check if torque is enabled
    
Usage:
    # Use LeRobot framework (default) - torque auto-enabled on connect
    python control.py
    
    # Use direct I2C control - shows torque control examples
    python control.py --direct
"""

import time
import sys
import argparse
from pathlib import Path

# Add the lerobot package to path
sys.path.insert(0, str(Path(__file__).parent.parent.parent / "src"))

# Try importing lerobot classes
try:
    from lerobot.robots.dofbotpro.robot_dofbotpro import DofbotPro
    from lerobot.robots.dofbotpro.config_dofbotpro import DofbotProConfig
    LEROBOT_AVAILABLE = True
except ImportError:
    LEROBOT_AVAILABLE = False

# Try importing direct control library
try:
    sys.path.insert(0, str(Path(__file__).parent.parent.parent.parent / "dofbotpro"))
    from dofbotpro import DofbotPro as DirectDofbotPro
    DIRECT_CONTROL_AVAILABLE = True
except ImportError:
    DIRECT_CONTROL_AVAILABLE = False


def main_lerobot():
    """Control the DOFBOT Pro robot using the LeRobot framework."""
    if not LEROBOT_AVAILABLE:
        print("ERROR: LeRobot framework not available. Use --direct flag instead.")
        sys.exit(1)
    
    # Create robot configuration
    # Default I2C bus is 7 for the DOFBOT Pro
    robot_config = DofbotProConfig(
        port="7",  # I2C bus number
        id="dofbotpro",
        use_degrees=True,  # Use degrees instead of normalized range
    )
    
    # Initialize robot
    robot = DofbotPro(robot_config)
    
    try:
        # Connect to robot
        print("Connecting to robot...")
        robot.connect(calibrate=True)  # Will calibrate if needed
        print("Robot connected!")
        # Note: Torque is automatically enabled during connect() via robot.configure()
        print("Torque automatically enabled (robot is ready to move)")
        
        # Example 1: Move all joints to a neutral position
        print("\n--- Example 1: Move to neutral position ---")
        neutral_action = {
            "joint1.pos": 90.0,
            "joint2.pos": 90.0,
            "joint3.pos": 90.0,
            "joint4.pos": 90.0,
            "joint5.pos": 90.0,
            "joint6.pos": 90.0,
        }
        robot.send_action(neutral_action)
        time.sleep(2)
        
        # Example 2: Read current position
        print("\n--- Example 2: Read current position ---")
        obs = robot.get_observation()
        print(f"Current positions: {obs}")
        
        # Example 3: Move to pick position
        print("\n--- Example 3: Move to pick position ---")
        pick_action = {
            "joint1.pos": 45.0,
            "joint2.pos": 60.0,
            "joint3.pos": 120.0,
            "joint4.pos": 0.0,
            "joint5.pos": 60.0,
            "joint6.pos": 180.0,  # Gripper closed
        }
        robot.send_action(pick_action)
        time.sleep(3)
        
        # Example 4: Open gripper
        print("\n--- Example 4: Open gripper ---")
        open_gripper_action = {
            "joint6.pos": 0.0,  # Gripper open
        }
        robot.send_action(open_gripper_action)
        time.sleep(1)
        
        # Example 5: Move to place position
        print("\n--- Example 5: Move to place position ---")
        place_action = {
            "joint1.pos": 135.0,
            "joint2.pos": 60.0,
            "joint3.pos": 120.0,
            "joint4.pos": 0.0,
            "joint5.pos": 60.0,
            "joint6.pos": 0.0,  # Gripper open
        }
        robot.send_action(place_action)
        time.sleep(3)
        
        # Example 6: Smooth motion sequence
        print("\n--- Example 6: Smooth motion sequence ---")
        for i in range(3):
            # Wave motion
            wave_action = {
                "joint1.pos": 90.0 + 30.0 * (i % 2),
                "joint2.pos": 60.0,
                "joint3.pos": 90.0,
                "joint4.pos": 0.0,
                "joint5.pos": 60.0,
                "joint6.pos": 90.0,
            }
            robot.send_action(wave_action)
            time.sleep(1.5)
        
        # Return to neutral
        print("\n--- Returning to neutral position ---")
        robot.send_action(neutral_action)
        time.sleep(2)
        
        # Final observation
        obs = robot.get_observation()
        print(f"\nFinal positions: {obs}")
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"\nError: {e}")
        raise
    finally:
        # Disconnect robot
        print("\nDisconnecting robot...")
        robot.disconnect()
        print("Robot disconnected. Goodbye!")


def main_direct():
    """Control the DOFBOT Pro robot using direct I2C control."""
    if not DIRECT_CONTROL_AVAILABLE:
        print("ERROR: Direct control library not available.")
        sys.exit(1)
    
    print("Using direct I2C control...")
    
    # Initialize robot with direct control
    dofbot = DirectDofbotPro(i2c_bus=7)
    
    try:
        print("Robot initialized on I2C bus 7")
        
        # Check torque status
        torque_status = dofbot.get_torque()
        print(f"Current torque status: {torque_status} (enabled)")
        
        # Enable torque (ensure it's enabled for movement)
        print("\n--- Enabling torque ---")
        dofbot.enable_torque(True)
        print("Torque enabled!")
        
        # Example 1: Move all joints to neutral position
        print("\n--- Example 1: Move to neutral position ---")
        dofbot.move_arms(90, 90, 90, 90, 90, 90, duration_ms=2000, delay=True)
        
        # Example 2: Read current positions
        print("\n--- Example 2: Read current positions ---")
        positions = dofbot.read_arms()
        print(f"Current positions: {positions}")
        
        # Example 3: Move to pick position
        print("\n--- Example 3: Move to pick position ---")
        dofbot.move_arms(45, 60, 120, 0, 60, 180, duration_ms=3000, delay=True)
        
        # Example 4: Open gripper
        print("\n--- Example 4: Open gripper ---")
        dofbot.move_arm(6, 0, duration_ms=1000, delay=True)
        
        # Example 5: Move to place position
        print("\n--- Example 5: Move to place position ---")
        dofbot.move_arms(135, 60, 120, 0, 60, 0, duration_ms=3000, delay=True)
        
        # Example 6: Smooth motion sequence
        print("\n--- Example 6: Smooth motion sequence ---")
        for i in range(3):
            angle1 = 90 + 30 * (i % 2)
            dofbot.move_arms(angle1, 60, 90, 0, 60, 90, duration_ms=1500, delay=True)
        
        # Return to neutral
        print("\n--- Returning to neutral position ---")
        dofbot.move_arms(90, 90, 90, 90, 90, 90, duration_ms=2000, delay=True)
        
        # Final read
        positions = dofbot.read_arms()
        print(f"\nFinal positions: {positions}")
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"\nError: {e}")
        raise
    finally:
        # Example: Demonstrate disabling torque
        print("\n--- Disabling torque (robot becomes compliant) ---")
        dofbot.enable_torque(False)
        print("Torque disabled - robot is now compliant")
        
        time.sleep(2)
        
        # Re-enable torque for safety
        print("\n--- Re-enabling torque ---")
        dofbot.enable_torque(True)
        print("Torque re-enabled")
        
        print("\nControl sequence complete. Goodbye!")


def main():
    """Main entry point with argument parsing."""
    parser = argparse.ArgumentParser(
        description="Control DOFBOT Pro robot programmatically",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Use LeRobot framework (default)
  python control.py
  
  # Use direct I2C control
  python control.py --direct
        """
    )
    parser.add_argument(
        "--direct",
        action="store_true",
        help="Use direct I2C control instead of LeRobot framework"
    )
    
    args = parser.parse_args()
    
    if args.direct:
        main_direct()
    else:
        main_lerobot()


if __name__ == "__main__":
    main()

