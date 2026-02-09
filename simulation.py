import pybullet as p
import pybullet_data
import time
import math
import random
import numpy as np
import csv
import matplotlib.pyplot as plt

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
        """
        # Get ground truth from PyBullet
        lin_vel, ang_vel = p.getBaseVelocity(robot_id)
        pos, orn = p.getBasePositionAndOrientation(robot_id)
        
        # Rotation matrix (world to body frame)
        rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        
        # === GYROSCOPE (±2000 dps range) ===
        ang_vel_body = rot_matrix.T @ np.array(ang_vel)
        gyro_dps_true = np.degrees(ang_vel_body)
        gyro_dps = gyro_dps_true + np.random.normal(0, 0.04, 3) 
        gyro_dps = np.clip(gyro_dps, -self.gyro_range, self.gyro_range)
        
        # === ACCELEROMETER (±8g range) ===
        lin_vel_vec = np.array(lin_vel)
        accel_world = (lin_vel_vec - self.last_lin_vel) / self.dt
        self.last_lin_vel = lin_vel_vec
        
        accel_body_no_gravity = rot_matrix.T @ accel_world
        gravity_body = rot_matrix.T @ np.array([0, 0, -9.81])
        accel_body_true = accel_body_no_gravity - gravity_body
        
        # Low-pass filter
        self.accel_filtered = self.alpha * accel_body_true + (1 - self.alpha) * self.accel_filtered
        accel_reading = self.accel_filtered + np.random.normal(0, 0.09, 3)
        accel_reading = np.clip(accel_reading, -self.accel_range, self.accel_range)
        
        return gyro_dps, accel_reading
    
    def get_wheel_speeds(self, robot_id, wheel_joints):
        joint_states = p.getJointStates(robot_id, wheel_joints)
        wheel_velocities = [state[1] for state in joint_states]
        return wheel_velocities

def main():
    # Connect to PyBullet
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
    
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        joint_name = info[1].decode('utf-8')
        if "joint" in joint_name:
            wheel_joints.append(i)
            p.setJointMotorControl2(robot_id, i, p.VELOCITY_CONTROL, force=0)
            # Normal friction:
            # p.changeDynamics(robot_id, i, lateralFriction=1.0)
            # Optimized friction (uncomment to test straight-line motion):
            p.changeDynamics(robot_id, i, lateralFriction=1.0, anisotropicFriction=[0, 1, 1])
    
    print(f"Found {len(wheel_joints)} wheel joints")
    print("\n" + "="*60)
    print("LSM6DSL SENSOR SIMULATION & TRAJECTORY VISUALIZATION")
    print("="*60)
    print("Accelerometer: ±8g range, 208 Hz ODR")
    print("Gyroscope: ±2000 dps range, 208 Hz ODR")
    print("Camera Lock: Press 'Y' to toggle")
    print("Trajectory: Real-time red lines + Plot on exit")
    print("="*60 + "\n")
    
    # Simulation parameters
    dt = 1./240.
    noise_std = {'gyro': 0.04, 'accel': 0.09}
    sensor_sim = LSM6DSL_Simulator(dt)
    
    # Trajectory and Camera Data
    trajectory_x = []
    trajectory_y = []
    last_visual_pos = [0, 0, 0]
    camera_locked = False
    
    # Timing
    display_time = 0
    start_time = time.time()
    sample_period = 1.0 / 208.0
    last_sample_time = 0
    
    log_file = open('sensor_data_lsm6dsl.txt', 'w')
    log_file.write("LSM6DSL Sensor Data Log\n")
    log_file.write("=" * 60 + "\n\n")

    # Wheel configurations to test:
    # 1. Rotate CW:  [-10.0, -10.0, -10.0, -10.0]
    # 2. Straight Y- : [-10.0, -10.0, 10.0, 10.0]  (What you have now)
    # 3. Straight X+ : [10.0, -10.0, -10.0, 10.0]
    wheel_target_speeds = [-10.0, -10.0, 10.0, 10.0] 

    try:
        sim_time = 0.0
        while p.isConnected():
            current_time = time.time() - start_time
            
            # Keyboard Events
            keys = p.getKeyboardEvents()
            # 121 is 'y' or 89 is 'Y'
            if ord('y') in keys and keys[ord('y')] & p.KEY_WAS_TRIGGERED:
                camera_locked = not camera_locked
                print(f"Camera Lock: {'ENABLED' if camera_locked else 'DISABLED'}")
            
            # Camera Follow Logic
            try:
                pos, orn = p.getBasePositionAndOrientation(robot_id)
            except p.error:
                break # Window likely closed
            
            if camera_locked:
                p.resetDebugVisualizerCamera(cameraDistance=1.5, cameraYaw=45, cameraPitch=-30, cameraTargetPosition=pos)
            
            # Trajectory Tracking
            if len(trajectory_x) == 0 or np.linalg.norm(np.array(pos[:2]) - np.array([trajectory_x[-1], trajectory_y[-1]])) > 0.01:
                trajectory_x.append(pos[0])
                trajectory_y.append(pos[1])
                # Draw line in GUI
                if len(trajectory_x) > 1:
                    p.addUserDebugLine([trajectory_x[-2], trajectory_y[-2], 0.01], 
                                     [trajectory_x[-1], trajectory_y[-1], 0.01], 
                                     lineColorRGB=[1, 0, 0], lineWidth=2, lifeTime=0)
            
            # Motor Control
            if len(wheel_target_speeds) == len(wheel_joints):
                 velocities = wheel_target_speeds
            else:
                 velocities = [-10.0] * len(wheel_joints)

            try:
                p.setJointMotorControlArray(robot_id, wheel_joints, p.VELOCITY_CONTROL, 
                                            targetVelocities=velocities, 
                                            forces=[10]*len(wheel_joints))
            except p.error:
                break # Connection lost
            
            p.stepSimulation()
            
            # Step physics and update sim time
            p.stepSimulation()
            sim_time += dt

            # Sensor Sampling (use simulated time)
            if sim_time - last_sample_time >= sample_period:
                last_sample_time = sim_time
                gyro_dps, accel_reading = sensor_sim.get_imu_data(robot_id, noise_std)
                wheel_velocities = sensor_sim.get_wheel_speeds(robot_id, wheel_joints)
                odom_formatted = [f"{vel:.2f}" for vel in wheel_velocities]
                
                if current_time - display_time >= 0.5:
                    output_lines = [
                        "-" * 60,
                        f"Time: {current_time:.2f} s  |  Camera Lock: {'ON' if camera_locked else 'OFF'}",
                        f"Gyro (dps):    [{gyro_dps[0]:8.2f}, {gyro_dps[1]:8.2f}, {gyro_dps[2]:8.2f}]",
                        f"Accel (m/s²):  [{accel_reading[0]:8.3f}, {accel_reading[1]:8.3f}, {accel_reading[2]:8.3f}]",
                        f"Odom (rad/s):  {odom_formatted}",
                        ""
                    ]
                    output_str = "\n".join(output_lines)
                    print(output_str)
                    log_file.write(output_str + "\n")
                    log_file.flush()
                    display_time = current_time

            time.sleep(dt)

    except KeyboardInterrupt:
        print("\nSimulation stopped by user.")
    finally:
        # Cleanup and Plotting
        log_file.close()
        print("Saving trajectory plot...")
        if len(trajectory_x) > 1:
            plt.figure(figsize=(10, 8))
            plt.plot(trajectory_x, trajectory_y, 'r-', linewidth=2, label='Robot Path')
            plt.plot(trajectory_x[0], trajectory_y[0], 'go', label='Start')
            plt.plot(trajectory_x[-1], trajectory_y[-1], 'bo', label='End')
            plt.xlabel('X Position (m)')
            plt.ylabel('Y Position (m)')
            plt.title('Robot Trajectory')
            plt.grid(True)
            plt.legend()
            plt.axis('equal')
            plt.savefig('trajectory_plot.png')
            print("Trajectory plot saved as 'trajectory_plot.png'")
        else:
            print("Not enough data for trajectory plot.")
        
        print("Simulation ended.")

if __name__ == "__main__":
    main()