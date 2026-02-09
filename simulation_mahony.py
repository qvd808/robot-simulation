import pybullet as p
import pybullet_data
import time
import math
import numpy as np
import matplotlib.pyplot as plt
import mahony_ffi as ffi
import create_robot_urdf
import ctypes
import argparse
import csv
import os

class LSM6DSL_Simulator:
    """Simulates LSM6DSL IMU sensor with realistic specifications"""
    
    def __init__(self, dt):
        self.dt = dt
        self.last_lin_vel = np.array([0.0, 0.0, 0.0])
        self.accel_filtered = np.array([0.0, 0.0, 0.0])
        self.alpha = 0.1  # Low-pass filter coefficient
        
        # LSM6DSL Specifications
        self.accel_range = 8.0 * 9.81  # ±8g in m/s²
        self.gyro_range = 2000.0  # ±2000 dps
        self.odr = 208  # Hz
        
    def get_imu_data(self, robot_id):
        """Calculate gyroscope and accelerometer readings"""
        try:
            lin_vel, ang_vel = p.getBaseVelocity(robot_id)
            pos, orn = p.getBasePositionAndOrientation(robot_id)
        except p.error:
            return None, None, None, None
        
        rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        
        # GYROSCOPE (rad/s in body frame)
        ang_vel_body = rot_matrix.T @ np.array(ang_vel)
        gyro_dps_true = np.degrees(ang_vel_body)
        gyro_dps = gyro_dps_true + np.random.normal(0, 0.04, 3) 
        gyro_dps = np.clip(gyro_dps, -self.gyro_range, self.gyro_range)
        gyro_rads = np.radians(gyro_dps)
        
        # ACCELEROMETER (m/s² in body frame)
        lin_vel_vec = np.array(lin_vel)
        accel_world = (lin_vel_vec - self.last_lin_vel) / self.dt
        self.last_lin_vel = lin_vel_vec
        
        accel_body_no_gravity = rot_matrix.T @ accel_world
        gravity_body = rot_matrix.T @ np.array([0, 0, -9.80665]) 
        accel_body_true = accel_body_no_gravity - gravity_body
        
        # Low-pass filter
        self.accel_filtered = self.alpha * accel_body_true + (1 - self.alpha) * self.accel_filtered
        accel_reading = self.accel_filtered + np.random.normal(0, 0.09, 3)
        accel_reading = np.clip(accel_reading, -self.accel_range, self.accel_range)
        
        return gyro_rads, accel_reading, lin_vel, orn

def main():
    parser = argparse.ArgumentParser(description="Mahony Filter Simulation with FFI")
    parser.add_argument("--duration", type=float, default=10.0, help="Simulation duration in seconds")
    parser.add_argument("--realtime", action="store_true", help="Run simulation in real-time sync")
    parser.add_argument("--csv", type=str, default="mahony_error_log.csv", help="Output CSV log file")
    args = parser.parse_args()

    # Connect to PyBullet
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.80665)
    
    # Load environment
    p.loadURDF("plane.urdf")
    create_robot_urdf.create_urdf()
    base_z = create_robot_urdf.get_base_height()
    robot_id = p.loadURDF("robot.urdf", [0, 0, base_z])
    
    # Find wheel joints
    num_joints = p.getNumJoints(robot_id)
    wheel_joints = []
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        if b"joint" in info[1]:
            wheel_joints.append(i)
            p.setJointMotorControl2(robot_id, i, p.VELOCITY_CONTROL, force=0)
            p.changeDynamics(robot_id, i, lateralFriction=1.0, anisotropicFriction=[0, 1, 1])

    # Simulation parameters
    dt = 1./240.
    sample_period = 1.0 / 208.0
    sensor_sim = LSM6DSL_Simulator(dt)
    
    # --- Initialize Mahony FFI ---
    try:
        filter_inst = ffi.init_filter(sample_freq=208.0, kp=2.0, ki=0.1)
        kin_inst = ffi.Kinematics()
    except Exception as e:
        print(f"Failed to initialize FFI: {e}")
        return

    # Data collection for plotting and logging
    times = []
    vel_true_x, vel_true_y = [], []
    vel_est_x, vel_est_y = [], []
    roll_true, pitch_true, yaw_true = [], [], []
    roll_est, pitch_est, yaw_est = [], [], []
    
    # CSV Setup
    csv_file = open(args.csv, mode='w', newline='')
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(['Time', 'Vx_True', 'Vx_Est', 'Vx_Err', 'Vy_True', 'Vy_Est', 'Vy_Err', 
                         'Roll_True', 'Roll_Est', 'Roll_Err', 'Pitch_True', 'Pitch_Est', 'Pitch_Err', 
                         'Yaw_True', 'Yaw_Est', 'Yaw_Err'])

    # Trajectory and UI
    trajectory_x, trajectory_y = [], []
    camera_locked = False
    display_time = 0
    start_real_time = time.time()
    
    sim_time = 0.0
    last_sample_time = 0.0
    
    # Motor control: Straight line
    wheel_target_speeds = [0, 0, 0, 0] 
    # wheel_target_speeds = [-10.0, -10.0, 10.0, 10.0] 

    print("="*80)
    print(f"MAHONY FFI SIMULATION (Duration: {args.duration}s)")
    print("-" * 80)
    print(f"{'Time':>6} | {'Vx Err':>8} | {'Vy Err':>8} | {'Roll Err':>8} | {'Ptch Err':>8} | {'Yaw Err':>8}")
    print("="*80)
    
    try:
        while sim_time < args.duration:
            # Check if still connected
            if not p.isConnected():
                break

            # Keyboard Events
            keys = p.getKeyboardEvents()
            if ord('y') in keys and keys[ord('y')] & p.KEY_WAS_TRIGGERED:
                camera_locked = not camera_locked
                print(f"Camera Lock: {'ENABLED' if camera_locked else 'DISABLED'}")
            
            # Position and Orientation
            pos, orn = p.getBasePositionAndOrientation(robot_id)
            
            if camera_locked:
                p.resetDebugVisualizerCamera(cameraDistance=1.5, cameraYaw=45, cameraPitch=-30, cameraTargetPosition=pos)
            
            # Trajectory Tracking
            if len(trajectory_x) == 0 or np.linalg.norm(np.array(pos[:2]) - np.array([trajectory_x[-1], trajectory_y[-1]])) > 0.01:
                trajectory_x.append(pos[0])
                trajectory_y.append(pos[1])
                if len(trajectory_x) > 1:
                    p.addUserDebugLine([trajectory_x[-2], trajectory_y[-2], 0.01], 
                                     [trajectory_x[-1], trajectory_y[-1], 0.01], 
                                     lineColorRGB=[1, 0, 0], lineWidth=2, lifeTime=0)

            # Motor Control
            p.setJointMotorControlArray(robot_id, wheel_joints, p.VELOCITY_CONTROL, 
                                        targetVelocities=wheel_target_speeds, 
                                        forces=[10]*len(wheel_joints))
            
            p.stepSimulation()
            sim_time += dt

            # Sensor Sampling
            if sim_time - last_sample_time >= sample_period:
                last_sample_time = sim_time
                
                # Get ground truth and sensor data
                gyro_rads, accel_ms2, lin_vel_true, orn_true = sensor_sim.get_imu_data(robot_id)
                if gyro_rads is None: break
                
                euler_true = p.getEulerFromQuaternion(orn_true) # (roll, pitch, yaw)
                
                # Update FFI
                attitude = ffi.update_filter(
                    filter_inst, 
                    gyro_rads[0], gyro_rads[1], gyro_rads[2],
                    accel_ms2[0], accel_ms2[1], accel_ms2[2]
                )
                
                imu_data = ffi.IMUData()
                imu_data.accel = ffi.Vector3(accel_ms2[0], accel_ms2[1], accel_ms2[2])
                imu_data.gyro = ffi.Vector3(gyro_rads[0], gyro_rads[1], gyro_rads[2])
                ffi.compute_velocity(filter_inst, kin_inst, imu_data, attitude, sample_period)
                
                # Calculate Errors
                vx_err = abs(lin_vel_true[0] - kin_inst.v_world.x)
                vy_err = abs(lin_vel_true[1] - kin_inst.v_world.y)
                
                r_true_deg = np.degrees(euler_true[0])
                p_true_deg = np.degrees(euler_true[1])
                y_true_deg = np.degrees(euler_true[2])
                
                r_err = abs(r_true_deg - attitude.euler_deg.roll)
                p_err = abs(p_true_deg - attitude.euler_deg.pitch)
                y_err = abs(y_true_deg - attitude.euler_deg.yaw)

                # Store data
                times.append(sim_time)
                vel_true_x.append(lin_vel_true[0])
                vel_true_y.append(lin_vel_true[1])
                vel_est_x.append(kin_inst.v_world.x)
                vel_est_y.append(kin_inst.v_world.y)
                
                roll_true.append(r_true_deg)
                pitch_true.append(p_true_deg)
                yaw_true.append(y_true_deg)
                
                roll_est.append(attitude.euler_deg.roll)
                pitch_est.append(attitude.euler_deg.pitch)
                yaw_est.append(attitude.euler_deg.yaw)

                # Log to CSV
                csv_writer.writerow([sim_time, lin_vel_true[0], kin_inst.v_world.x, vx_err,
                                     lin_vel_true[1], kin_inst.v_world.y, vy_err,
                                     r_true_deg, attitude.euler_deg.roll, r_err,
                                     p_true_deg, attitude.euler_deg.pitch, p_err,
                                     y_true_deg, attitude.euler_deg.yaw, y_err])

                # Status UI
                if sim_time - display_time >= 0.5:
                    print(f"{sim_time:6.2f}s | {vx_err:8.3f} | {vy_err:8.3f} | {r_err:8.2f} | {p_err:8.2f} | {y_err:8.2f}")
                    display_time = sim_time

            if args.realtime:
                expected_real_time = sim_time
                actual_real_time = time.time() - start_real_time
                if actual_real_time < expected_real_time:
                    time.sleep(expected_real_time - actual_real_time)

    except KeyboardInterrupt:
        print("\nSimulation interrupted.")
    finally:
        csv_file.close()
        # Only try to disconnect if still connected
        try:
            if p.isConnected():
                p.disconnect()
        except p.error:
            pass
        
        if not times:
            print("No data collected.")
            return

        # Plotting
        print("\n" + "="*80)
        print("Generating comprehensive analysis plots...")
        fig, axs = plt.subplots(3, 2, figsize=(15, 12))
        
        # Velocity X
        axs[0, 0].plot(times, vel_true_x, label='True Vx')
        axs[0, 0].plot(times, vel_est_x, '--', label='Est Vx')
        axs[0, 0].set_title('Velocity X Comparison')
        axs[0, 0].set_ylabel('m/s')
        axs[0, 0].legend()
        axs[0, 0].grid(True)
        
        # Velocity Y
        axs[0, 1].plot(times, vel_true_y, label='True Vy')
        axs[0, 1].plot(times, vel_est_y, '--', label='Est Vy')
        axs[0, 1].set_title('Velocity Y Comparison')
        axs[0, 1].set_ylabel('m/s')
        axs[0, 1].legend()
        axs[0, 1].grid(True)
        
        # Velocity Errors
        axs[1, 0].plot(times, np.abs(np.array(vel_true_x)-np.array(vel_est_x)), label='Vx Error')
        axs[1, 0].plot(times, np.abs(np.array(vel_true_y)-np.array(vel_est_y)), label='Vy Error')
        axs[1, 0].set_title('Velocity Error Magnitude')
        axs[1, 0].set_ylabel('m/s')
        axs[1, 0].legend()
        axs[1, 0].grid(True)
        
        # Roll
        axs[1, 1].plot(times, roll_true, label='True Roll')
        axs[1, 1].plot(times, roll_est, '--', label='Est Roll')
        axs[1, 1].set_title('Roll Attitude (deg)')
        axs[1, 1].set_ylabel('Degrees')
        axs[1, 1].legend()
        axs[1, 1].grid(True)
        
        # Pitch
        axs[2, 0].plot(times, pitch_true, label='True Pitch')
        axs[2, 0].plot(times, pitch_est, '--', label='Est Pitch')
        axs[2, 0].set_title('Pitch Attitude (deg)')
        axs[2, 0].set_ylabel('Degrees')
        axs[2, 0].legend()
        axs[2, 0].grid(True)
        
        # Yaw
        axs[2, 1].plot(times, yaw_true, label='True Yaw')
        axs[2, 1].plot(times, yaw_est, '--', label='Est Yaw')
        axs[2, 1].set_title('Yaw Attitude (deg)')
        axs[2, 1].set_ylabel('Degrees')
        axs[2, 1].legend()
        axs[2, 1].grid(True)
        
        plt.tight_layout()
        plt.savefig('mahony_comprehensive_analysis.png')
        print(f"Analysis plot saved as 'mahony_comprehensive_analysis.png'")
        
        # Trajectory Plot
        plt.figure(figsize=(8, 8))
        plt.plot(trajectory_x, trajectory_y, 'r-', label='Robot Path')
        plt.title('Robot Trajectory')
        plt.xlabel('X (m)')
        plt.ylabel('Y (m)')
        plt.grid(True)
        plt.axis('equal')
        plt.savefig('mahony_trajectory.png')
        print("Trajectory plot saved as 'mahony_trajectory.png'")
        print(f"Detailed error logs saved to '{args.csv}'")
        print("="*80)
        
        plt.show()

if __name__ == "__main__":
    main()
