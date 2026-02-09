import pybullet as p
import pybullet_data
import time
import math
import random
import numpy as np
import csv
import sys
import argparse


class LSM6DSL_Simulator:
    """Simulates LSM6DSL IMU sensor with realistic specifications"""
    
    def __init__(self, dt):
        self.dt = dt
        self.last_lin_vel = np.array([0.0, 0.0, 0.0])
        self.accel_filtered = np.array([0.0, 0.0, 0.0])
        self.alpha = 0.1  # Low-pass filter coefficient
        
        # LSM6DSL Specifications from datasheet
        # Accelerometer: ±8g full scale
        self.accel_sensitivity = 0.244  # mg/LSB for ±8g
        self.accel_range = 8.0 * 9.81  # ±8g in m/s²
        
        # Gyroscope: ±2000 dps full scale  
        self.gyro_sensitivity = 70.0  # mdps/LSB for ±2000 dps
        self.gyro_range = 2000.0  # ±2000 degrees per second
        
        # ODR = 208 Hz (from datasheet Table 52 and Table 55)
        self.odr = 208  # Hz
        
    def get_imu_data(self, robot_id, noise_std):
        """
        Calculate gyroscope and accelerometer readings with LSM6DSL physics
        
        Returns:
            gyro_dps: Angular velocity in body frame (deg/s) - LSM6DSL range ±2000 dps
            accel_reading: Specific force in body frame (m/s²) - LSM6DSL range ±8g
        """
        # Get ground truth from PyBullet
        lin_vel, ang_vel = p.getBaseVelocity(robot_id)
        pos, orn = p.getBasePositionAndOrientation(robot_id)
        
        # Rotation matrix (world to body frame)
        rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        
        # === GYROSCOPE (±2000 dps range) ===
        # Transform angular velocity to body frame
        ang_vel_body = rot_matrix.T @ np.array(ang_vel)
        
        # Convert to degrees per second
        gyro_dps_true = np.degrees(ang_vel_body)
        
        # Add sensor noise (from datasheet: typical 4 mdps/√Hz in high-performance mode)
        # At 208 Hz ODR: noise ≈ 4 * sqrt(208/2) ≈ 40 mdps RMS
        gyro_dps = gyro_dps_true + np.random.normal(0, 0.04, 3)  # 40 mdps noise
        
        # Clamp to sensor range
        gyro_dps = np.clip(gyro_dps, -self.gyro_range, self.gyro_range)
        
        # === ACCELEROMETER (±8g range) ===
        # Calculate world-frame acceleration via numerical differentiation
        lin_vel_vec = np.array(lin_vel)
        accel_world = (lin_vel_vec - self.last_lin_vel) / self.dt
        self.last_lin_vel = lin_vel_vec
        
        # Transform to body frame
        accel_body_no_gravity = rot_matrix.T @ accel_world
        
        # Add gravity effect (accelerometer measures specific force)
        # When at rest, accelerometer reads upward gravity [0, 0, 9.81]
        gravity_body = rot_matrix.T @ np.array([0, 0, -9.81])
        accel_body_true = accel_body_no_gravity - gravity_body
        
        # Low-pass filter to reduce numerical differentiation noise
        self.accel_filtered = self.alpha * accel_body_true + (1 - self.alpha) * self.accel_filtered
        
        # Add sensor noise (from datasheet: 90 μg/√Hz for ±8g in high-performance mode)
        # At 208 Hz ODR: noise ≈ 90 * sqrt(208/2) * 9.81/1000 ≈ 0.09 m/s² RMS
        accel_reading = self.accel_filtered + np.random.normal(0, 0.09, 3)
        
        # Clamp to sensor range
        accel_reading = np.clip(accel_reading, -self.accel_range, self.accel_range)
        
        return gyro_dps, accel_reading
    
    def get_wheel_speeds(self, robot_id, wheel_joints):
        """
        Get wheel encoder readings (joint velocities)
        
        Returns:
            List of wheel velocities in rad/s
        """
        joint_states = p.getJointStates(robot_id, wheel_joints)
        wheel_velocities = [state[1] for state in joint_states]
        return wheel_velocities


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nogui", action="store_true", help="Run without GUI (DIRECT)")
    parser.add_argument("--duration", type=float, default=2.0, help="Simulation duration in seconds for headless mode")
    args = parser.parse_args()

    # Connect to PyBullet
    if args.nogui:
        p.connect(p.DIRECT)
    else:
        p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    
    # Load ground plane
    plane_id = p.loadURDF("plane.urdf")
    
    # Generate the robot URDF first and load at correct height
    import create_robot_urdf
    create_robot_urdf.create_urdf()
    base_z = create_robot_urdf.get_base_height()
    robot_id = p.loadURDF("robot.urdf", [0, 0, base_z])
    
    # Find wheel joints
    num_joints = p.getNumJoints(robot_id)
    wheel_joints = []
    print(f"Total Joints: {num_joints}")
    
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        joint_name = info[1].decode('utf-8')
        if "joint" in joint_name:
            wheel_joints.append(i)
            # Disable motors completely - no velocity control
            p.setJointMotorControl2(robot_id, i, p.VELOCITY_CONTROL, force=0)
            # Set friction properties
            p.changeDynamics(robot_id, i, lateralFriction=0.8)
    
    print(f"Found {len(wheel_joints)} wheel joints")
    print("\n" + "="*60)
    print("LSM6DSL SENSOR SIMULATION - STATIONARY MODE")
    print("="*60)
    print("Accelerometer: ±8g range, 208 Hz ODR")
    print("Gyroscope: ±2000 dps range, 208 Hz ODR")
    print("Noise: Realistic LSM6DSL characteristics")
    print("Robot: STATIONARY (no wheel motors)")
    print("="*60 + "\n")
    print("Starting simulation...")
    
    # Simulation parameters
    dt = 1./240.  # Physics timestep (240 Hz)
    
    # LSM6DSL-specific noise levels (from datasheet)
    noise_std = {
        'gyro': 0.04,   # 40 mdps RMS noise at 208 Hz
        'accel': 0.09   # ~0.09 m/s² RMS noise at 208 Hz
    }
    
    # Initialize LSM6DSL sensor simulator
    sensor_sim = LSM6DSL_Simulator(dt)
    
    # Timing variables (use simulated time, not wall time)
    display_time = 0.0
    sim_time = 0.0
    dt = 1.0 / 240.0  # Physics timestep (240 Hz)

    # Sample at LSM6DSL ODR (208 Hz)
    sample_period = 1.0 / 208.0  # ~4.81 ms
    last_sample_time = 0.0
    
    # Open log file for recording sensor data
    log_file = open('sensor_data_lsm6dsl_stationary.txt', 'w')
    log_file.write("LSM6DSL Sensor Data Log - STATIONARY MODE\n")
    log_file.write("=" * 60 + "\n")
    log_file.write("Accelerometer: ±8g range, 208 Hz ODR\n")
    log_file.write("Gyroscope: ±2000 dps range, 208 Hz ODR\n")
    log_file.write("Robot: NO wheel motors - stationary\n")
    log_file.write("=" * 60 + "\n\n")

    # Main simulation loop (runs until disconnected or duration reached in headless)
    sim_duration = args.duration if args.nogui else None
    while p.isConnected() and (sim_duration is None or sim_time < sim_duration):
        # NO MOTOR CONTROL - robot is stationary

        # Step the simulation
        p.stepSimulation()
        sim_time += dt

        # Sample at LSM6DSL ODR (208 Hz)
        if sim_time - last_sample_time >= sample_period:
            last_sample_time = sim_time
            
            # Get sensor data
            gyro_dps, accel_reading = sensor_sim.get_imu_data(robot_id, noise_std)
            wheel_velocities = sensor_sim.get_wheel_speeds(robot_id, wheel_joints)
            
            # Format wheel velocities for display
            odom_formatted = [f"{vel:.2f}" for vel in wheel_velocities]
            
            # Log sensor data every 0.5 seconds (for display)
            if sim_time - display_time >= 0.5:
                output_lines = [
                    "-" * 60,
                    f"Time: {sim_time:.2f} s  |  ODR: 208 Hz  |  Sample Period: {sample_period*1000:.2f} ms",
                    f"Gyro (dps):    [{gyro_dps[0]:8.2f}, {gyro_dps[1]:8.2f}, {gyro_dps[2]:8.2f}]  (±2000 dps)",
                    f"Accel (m/s²):  [{accel_reading[0]:8.3f}, {accel_reading[1]:8.3f}, {accel_reading[2]:8.3f}]  (±8g = ±78.48 m/s²)",
                    f"Accel (g):     [{accel_reading[0]/9.81:8.3f}, {accel_reading[1]/9.81:8.3f}, {accel_reading[2]/9.81:8.3f}]",
                    f"Odom (rad/s):  {odom_formatted}",
                    ""
                ]
                
                output_str = "\n".join(output_lines)
                print(output_str)
                log_file.write(output_str + "\n")
                log_file.flush()

                display_time = sim_time

        # Sleep only when running with GUI to keep real-time pace
        if not args.nogui:
            time.sleep(dt)

    # Cleanup (will only reach here if simulation is disconnected)
    log_file.close()
    print("Simulation ended. Sensor data saved to sensor_data_lsm6dsl_stationary.txt")


if __name__ == "__main__":
    main()