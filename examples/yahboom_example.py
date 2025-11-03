#!/usr/bin/env python3
"""
Example script demonstrating how to use YahboomMotorsBus to control Yahboom P15M motors
via I2C communication (e.g., DOFBOT Pro).

This example shows:
- Connecting to I2C bus
- Reading motor positions
- Writing motor positions
- Setting up calibration (position limits)
- Enabling/disabling torque
- Error handling
"""

import sys
from pathlib import Path

# Add the src directory to the Python path so we can import lerobot
# This allows running the script directly from the examples directory
lerobot_dir = Path(__file__).parent.parent
src_dir = lerobot_dir / "src"
if src_dir.exists():
    sys.path.insert(0, str(src_dir))

import time
from lerobot.motors.yahboom import YahboomMotorsBus
from lerobot.motors.motors_bus import Motor, MotorCalibration, MotorNormMode


def main():
    # ============================================================================
    # Setup: Create MotorsBus instance
    # ============================================================================
    print("Initializing YahboomMotorsBus...")
    
    # Define motors: map motor names to Motor objects
    # The model "p15m" refers to Yahboom P15M servos
    # norm_mode specifies how values are normalized (use DEGREES for angle-based operations)
    motors = {
        "joint1": Motor(id=1, model="p15m", norm_mode=MotorNormMode.DEGREES),
        "joint2": Motor(id=2, model="p15m", norm_mode=MotorNormMode.DEGREES),
        "joint3": Motor(id=3, model="p15m", norm_mode=MotorNormMode.DEGREES),
        "joint4": Motor(id=4, model="p15m", norm_mode=MotorNormMode.DEGREES),
        "joint5": Motor(id=5, model="p15m", norm_mode=MotorNormMode.DEGREES),
        "joint6": Motor(id=6, model="p15m", norm_mode=MotorNormMode.DEGREES),

    }
    
    # Create the bus instance
    # Port should be the I2C bus number as a string (e.g., "7" for /dev/i2c-7)
    bus = YahboomMotorsBus(
        port="7",  # I2C bus number
        motors=motors,
    )
    
    try:
        # ============================================================================
        # Connect to the I2C bus
        # ============================================================================
        print("\nConnecting to I2C bus...")
        bus.connect()
        print("Connected successfully!")
        
        # ============================================================================
        # Ping motors to verify connection
        # ============================================================================
        print("\nPinging motors...")
        for motor_name in motors.keys():
            model_number = bus.ping(motor_name)
            if model_number is not None:
                print(f"  {motor_name} (ID={bus.motors[motor_name].id}): OK")
            else:
                print(f"  {motor_name} (ID={bus.motors[motor_name].id}): FAILED")
        
        # ============================================================================
        # Setup calibration (position limits)
        # ============================================================================
        print("\nSetting up calibration...")
        
        # Option 1: Use default full range limits (900-3100 for standard range)
        # The bus will use defaults if no calibration is provided
        
        # Option 2: Set custom limits manually
        calibration = {}
        for motor_name, motor in motors.items():
            # Standard range: 900-3100 (0-180°)
            # You can adjust these based on your robot's physical limits
            calibration[motor_name] = MotorCalibration(
                id=motor.id,
                drive_mode=0,
                homing_offset=0,  # Not used for I2C
                range_min=1000,  # Minimum position (adjust based on your setup)
                range_max=3000,  # Maximum position (adjust based on your setup)
            )
        
        bus.write_calibration(calibration)
        print("Calibration set successfully!")
        
        # ============================================================================
        # Enable torque (motors must have torque enabled to move)
        # ============================================================================
        print("\nEnabling torque on all motors...")
        bus.enable_torque()
        print("Torque enabled - motors are now ready to move")
        
        # Option 3: Record ranges of motion (requires disabling torque first)
        # Uncomment this section if you want to automatically record limits:
        # print("\nRecording ranges of motion...")
        # bus.disable_torque()
        # print("Torque disabled - manually move motors to their limits")
        # time.sleep(10)  # Give time to move motors
        # range_mins, range_maxes = bus.record_ranges_of_motion()
        # calibration = {
        #     motor: MotorCalibration(
        #         id=bus.motors[motor].id,
        #         drive_mode=0,
        #         homing_offset=0,
        #         range_min=range_mins[motor],
        #         range_max=range_maxes[motor],
        #     )
        #     for motor in bus.motors
        # }
        # bus.write_calibration(calibration)
        # bus.enable_torque()
        
        # ============================================================================
        # Move one motor at a time to 90 degrees and read position
        # ============================================================================
        print("\n" + "="*60)
        print("Moving each motor to 90 degrees (one at a time)")
        print("="*60)
        
        # Move each motor one at a time to 90 degrees
        for motor_name in motors.keys():
            print(f"\n--- Testing {motor_name} ---")
            
            # Enable torque BEFORE reading or writing - critical for movement
            print(f"  Enabling torque...")
            try:
                bus.enable_torque()
                print(f"  Torque enabled successfully")
            except Exception as e:
                print(f"  ERROR: Failed to enable torque: {e}")
                import traceback
                traceback.print_exc()
                continue
            
            # Wait to ensure torque is enabled
            time.sleep(0.3)  # Longer delay to ensure torque command is processed
            
            # Read initial position
            try:
                initial_pos = bus.read("Present_Position", motor_name, normalize=True, num_retry=2)
                print(f"  Initial position: {initial_pos:.2f}°")
            except Exception as e:
                print(f"  Warning: Could not read initial position: {e}")
                continue
            
            # Enable torque again right before moving to be absolutely sure
            print(f"  Re-enabling torque before move...")
            try:
                bus.enable_torque()
                time.sleep(0.2)  # Wait after enabling
            except Exception as e:
                print(f"  ERROR: Failed to enable torque before move: {e}")
                continue
            
            # Move to 90 degrees
            print(f"  Moving {motor_name} to 90°...")
            try:
                bus.write("Goal_Position", motor_name, 90.0, normalize=True)
                print(f"  Write command sent successfully")
            except Exception as e:
                print(f"  Error writing position: {e}")
                import traceback
                traceback.print_exc()
                continue
            
            # Wait for movement to complete
            time.sleep(3.0)
            
            # Read final position
            try:
                final_pos = bus.read("Present_Position", motor_name, normalize=True, num_retry=3)
                print(f"  Final position: {final_pos:.2f}°")
                
                # Calculate difference from target
                diff = abs(final_pos - 90.0)
                print(f"  Target: 90.00°, Actual: {final_pos:.2f}°, Difference: {diff:.2f}°")
                
                # Also read raw position for reference
                raw_pos = bus.read("Present_Position", motor_name, normalize=False, num_retry=2)
                print(f"  Raw position: {raw_pos} (controller units)")
                
            except Exception as e:
                print(f"  Error reading position: {e}")
                # Try once more after additional wait
                time.sleep(1.0)
                try:
                    final_pos = bus.read("Present_Position", motor_name, normalize=True, num_retry=3)
                    print(f"  Final position (retry): {final_pos:.2f}°")
                    diff = abs(final_pos - 90.0)
                    print(f"  Target: 90.00°, Actual: {final_pos:.2f}°, Difference: {diff:.2f}°")
                except Exception as e2:
                    print(f"  Still could not read position: {e2}")
        
        print("\n" + "="*60)
        print("Test completed!")
        print("="*60)
        
    except Exception as e:
        print(f"\nError occurred: {e}")
        import traceback
        traceback.print_exc()
    
    finally:
        # ============================================================================
        # Cleanup: Disconnect properly
        # ============================================================================
        print("\nDisconnecting...")
        try:
            bus.disconnect(disable_torque=True)
            print("Disconnected successfully")
        except Exception as e:
            print(f"Error during disconnect: {e}")


if __name__ == "__main__":
    main()

