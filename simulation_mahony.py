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
    """Simulates LSM6DSL IMU sensor with realistic specifications and ODR decoupling"""
    
    def __init__(self, dt, odr, use_bias=False, use_misalignment=False):
        self.dt = dt
        self.odr = odr
        self.sample_period = 1.0 / odr
        self.last_update_time = -1.0
        
        self.last_lin_vel = np.array([0.0, 0.0, 0.0])
        self.accel_filtered = np.array([0.0, 0.0, 0.0])
        self.alpha = 0.1  # Low-pass filter coefficient
        
        # --- Configurable Sensor Errors ---
        # 1. Accelerometer Bias (m/s²)
        self.accel_bias = np.array([0.04, -0.02, 0.01]) if use_bias else np.zeros(3)
        
        # 2. Gyroscope Bias (rad/s)
        self.gyro_bias = np.array([0.002, -0.001, 0.0]) if use_bias else np.zeros(3)
        
        # 3. Mounting Misalignment
        if use_misalignment:
            tilt_x = np.radians(0.5); tilt_y = np.radians(-0.3)
            rx = np.array([[1, 0, 0], [0, math.cos(tilt_x), -math.sin(tilt_x)], [0, math.sin(tilt_x), math.cos(tilt_x)]])
            ry = np.array([[math.cos(tilt_y), 0, math.sin(tilt_y)], [0, 1, 0], [-math.sin(tilt_y), 0, math.cos(tilt_y)]])
            self.misalignment = rx @ ry
        else:
            self.misalignment = np.eye(3)
        
        # Buffer for "stale" hardware data
        self.current_gyro = np.zeros(3)
        self.current_accel = np.zeros(3)
        self.current_odom_lin_vel = np.zeros(3)
        self.current_orn = [0, 0, 0, 1]
        
        # LSM6DSL Specifications
        self.accel_range = 8.0 * 9.81
        self.gyro_range = 2000.0
        
    def get_imu_data(self, robot_id, sim_time):
        """
        Mimics hardware register updates with biases and misalignment.
        """
        if sim_time - self.last_update_time >= self.sample_period or self.last_update_time < 0:
            try:
                lin_vel, ang_vel = p.getBaseVelocity(robot_id)
                pos, orn = p.getBasePositionAndOrientation(robot_id)
            except p.error:
                return None, None, None, None
            
            rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
            
            # GYROSCOPE
            ang_vel_body = rot_matrix.T @ np.array(ang_vel)
            gyro_dps_true = np.degrees(ang_vel_body)
            # Add noise + bias
            gyro_dps = gyro_dps_true + np.random.normal(0, 0.04, 3) #+ np.degrees(self.gyro_bias)
            gyro_dps = np.clip(gyro_dps, -self.gyro_range, self.gyro_range)
            self.current_gyro = np.radians(gyro_dps)
            
            # ACCELEROMETER
            lin_vel_vec = np.array(lin_vel)
            update_dt = self.sample_period if self.last_update_time >= 0 else self.dt
            accel_world = (lin_vel_vec - self.last_lin_vel) / update_dt
            self.last_lin_vel = lin_vel_vec
            
            accel_body_no_gravity = rot_matrix.T @ accel_world
            gravity_body = rot_matrix.T @ np.array([0, 0, -9.80665]) 
            accel_body_true = accel_body_no_gravity - gravity_body
            
            # Apply misalignment 
            accel_misaligned = self.misalignment @ accel_body_true
            
            # Filter + Bias + Noise
            self.accel_filtered = self.alpha * accel_misaligned + (1 - self.alpha) * self.accel_filtered
            accel_reading = self.accel_filtered + np.random.normal(0, 0.09, 3) #+ self.accel_bias
            self.current_accel = np.clip(accel_reading, -self.accel_range, self.accel_range)
            
            self.current_odom_lin_vel = lin_vel
            self.current_orn = orn
            self.last_update_time = sim_time
            
        return self.current_gyro, self.current_accel, self.current_odom_lin_vel, self.current_orn

def main():
    parser = argparse.ArgumentParser(description="Firmware-Style Mahony FFI Simulation")
    parser.add_argument("--duration", type=float, default=10.0, help="Simulation duration in seconds")
    parser.add_argument("--realtime", action="store_true", help="Run simulation in real-time sync")
    parser.add_argument("--robot-freq", type=float, default=208.0, help="Firmware loop frequency (Hz)")
    parser.add_argument("--sensor-odr", type=float, default=208.0, help="Hardware IMU Output Data Rate (Hz)")
    parser.add_argument("--filter-freq", type=float, default=208.0, help="Frequency Mahony filter expects (Hz)")
    args = parser.parse_args()

    # Connect and Setup
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.80665)
    p.loadURDF("plane.urdf")
    create_robot_urdf.create_urdf()
    robot_id = p.loadURDF("robot.urdf", [0, 0, create_robot_urdf.get_base_height()])
    
    # Motor Setup
    wheel_joints = []
    for i in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, i)
        if b"joint" in info[1]:
            wheel_joints.append(i)
            p.setJointMotorControl2(robot_id, i, p.VELOCITY_CONTROL, force=0)
            p.changeDynamics(robot_id, i, lateralFriction=1.0, anisotropicFriction=[0, 1, 1])

    # --- FIRMWARE INITIALIZATION (Equivalent to test_init and test_sensor_fusion_real_data_init) ---
    sensor_ptr = ffi.sensor_init()
    if not sensor_ptr:
        print("Error: Could not initialize C sensor board mock.")
        return
        
    try:
        filter_inst = ffi.init_filter(sample_freq=args.filter_freq, kp=2.0, ki=0.1)
    except Exception as e:
        print(f"Failed to initialize filter: {e}")
        return
        
    attitude_inst = ffi.Attitude()
    
class KinematicsShadow:
    """Python shadow of the C kinematics_t to track velocity drift"""
    def __init__(self):
        self.v_world = np.array([0.0, 0.0, 0.0])
        self.xl_prev = np.array([0.0, 0.0, 0.0])
        self.flag = False

    def update(self, xl_linear, dt):
        if dt <= 0: return
        if self.flag:
            dv = 0.5 * (self.xl_prev + xl_linear) * dt
        else:
            dv = xl_linear * dt
            self.flag = True
        self.v_world += dv
        self.xl_prev = xl_linear

def main():
    parser = argparse.ArgumentParser(description="Firmware-Style Mahony FFI Simulation")
    parser.add_argument("--duration", type=float, default=10.0, help="Simulation duration in seconds")
    parser.add_argument("--realtime", action="store_true", help="Run simulation in real-time sync")
    parser.add_argument("--robot-freq", type=float, default=208.0, help="Firmware loop frequency (Hz)")
    parser.add_argument("--sensor-odr", type=float, default=208.0, help="Hardware IMU Output Data Rate (Hz)")
    parser.add_argument("--filter-freq", type=float, default=208.0, help="Frequency Mahony filter expects (Hz)")
    parser.add_argument("--use-bias", action="store_true", help="Enable realistic sensor biases")
    parser.add_argument("--use-misalignment", action="store_true", help="Enable PCB mounting misalignment")
    args = parser.parse_args()

    # Connect and Setup
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.80665)
    p.loadURDF("plane.urdf")
    create_robot_urdf.create_urdf()
    robot_id = p.loadURDF("robot.urdf", [0, 0, create_robot_urdf.get_base_height()])
    
    # Motor Setup
    wheel_joints = []
    for i in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, i)
        if b"joint" in info[1]:
            wheel_joints.append(i)
            p.setJointMotorControl2(robot_id, i, p.VELOCITY_CONTROL, force=0)
            p.changeDynamics(robot_id, i, lateralFriction=1.0, anisotropicFriction=[0, 1, 1])

    # --- FIRMWARE INITIALIZATION ---
    sensor_ptr = ffi.sensor_init()
    if not sensor_ptr:
        print("Error: Could not initialize C sensor board mock.")
        return
        
    try:
        filter_inst = ffi.init_filter(sample_freq=args.filter_freq, kp=2.0, ki=0.1)
    except Exception as e:
        print(f"Failed to initialize filter: {e}")
        return
        
    attitude_inst = ffi.Attitude()
    kin_shadow = KinematicsShadow()
    
    # Simulation logic
    dt = 1./240.
    robot_dt = 1.0 / args.robot_freq
    sensor_sim = LSM6DSL_Simulator(dt, args.sensor_odr, 
                                   use_bias=args.use_bias, 
                                   use_misalignment=args.use_misalignment)
    
    # Data Tracking
    times, vel_true_x, vel_true_y, vel_est_x, vel_est_y = [], [], [], [], []
    roll_true, roll_est, pitch_true, pitch_est, yaw_true, yaw_est = [], [], [], [], [], []
    trajectory_x, trajectory_y = [], []
    
    sim_time = 0.0
    last_robot_time = 0.0
    display_time = 0
    start_real_time = time.time()
    
    # wheel_target_speeds = [-10.0, -10.0, 10.0, 10.0] 
    wheel_target_speeds = [0.0, 0.0, 0.0, 0.0] 

    print("="*80)
    print(f"FIRMWARE-STYLE SIMULATION with REALISTIC SENSOR DRIFT")
    print("-" * 80)
    print(f"{'Time':>6} | {'Vx':>8} | {'Vx Err':>8} | {'Roll Err':>8} | {'Ptch Err':>8} | {'Yaw Err':>8}")
    print("="*80)

    try:
        while sim_time < args.duration:
            if not p.isConnected(): break

            p.setJointMotorControlArray(robot_id, wheel_joints, p.VELOCITY_CONTROL, 
                                        targetVelocities=wheel_target_speeds, forces=[10]*len(wheel_joints))
            p.stepSimulation()
            sim_time += dt

            # Draw trajectory
            pos, orn = p.getBasePositionAndOrientation(robot_id)
            if len(trajectory_x) == 0 or np.linalg.norm(np.array(pos[:2]) - np.array([trajectory_x[-1], trajectory_y[-1]])) > 0.01:
                trajectory_x.append(pos[0]); trajectory_y.append(pos[1])

            # --- FIRMWARE LOOP CYCLE ---
            if sim_time - last_robot_time >= robot_dt:
                last_robot_time = sim_time
                
                # 1. Physics Engine generates IMU data
                gyro, accel, lin_vel_gt, orn_gt = sensor_sim.get_imu_data(robot_id, sim_time)
                if gyro is None: break
                
                # 2. Push generated data into C "Hardware Registers"
                ffi.set_hardware_data(accel[0], accel[1], accel[2], gyro[0], gyro[1], gyro[2])
                
                # 3. Call C flow
                ffi.run_firmware_cycle(sensor_ptr, filter_inst, attitude_inst)
                
                # 4. Shadow Kinematics (to visualize what C side is doing internally)
                # This matches the C logic: body_to_world -> world_to_linear -> kin_update
                q = attitude_inst.quaternion
                w = q.q0; x = q.q1; y = q.q2; z = q.q3
                R = np.array([
                    [1 - 2*(y*y + z*z),     2*(x*y - w*z),     2*(x*z + w*y)],
                    [2*(x*y + w*z),     1 - 2*(x*x + z*z),     2*(y*z - w*x)],
                    [2*(x*z - w*y),         2*(y*z + w*x), 1 - 2*(x*x + y*y)]
                ])
                world_xl = R @ accel
                linear_xl = world_xl - np.array([0, 0, 9.80665])
                kin_shadow.update(linear_xl, 1.0/args.filter_freq)

                # Track data for plots
                times.append(sim_time)
                vel_true_x.append(lin_vel_gt[0]); vel_true_y.append(lin_vel_gt[1])
                vel_est_x.append(kin_shadow.v_world[0]); vel_est_y.append(kin_shadow.v_world[1])

                roll_gt, pitch_gt, yaw_gt = np.degrees(p.getEulerFromQuaternion(orn_gt))
                roll_true.append(roll_gt); pitch_true.append(pitch_gt); yaw_true.append(yaw_gt)
                roll_est.append(attitude_inst.euler_deg.roll)
                pitch_est.append(attitude_inst.euler_deg.pitch)
                yaw_est.append(attitude_inst.euler_deg.yaw)

                # Status
                if sim_time - display_time >= 0.5:
                    vx_err = abs(lin_vel_gt[0] - kin_shadow.v_world[0])
                    r_err = abs(roll_gt - attitude_inst.euler_deg.roll)
                    p_err = abs(pitch_gt - attitude_inst.euler_deg.pitch)
                    y_err = abs(yaw_gt - attitude_inst.euler_deg.yaw)
                    print(f"{sim_time:6.2f}s | {kin_shadow.v_world[0]:8.3f} | {vx_err:8.3f} | {r_err:8.2f} | {p_err:8.2f} | {y_err:8.2f}")
                    display_time = sim_time

    except KeyboardInterrupt: pass
    finally:
        try:
            if p.isConnected(): p.disconnect()
        except: pass
        
        # Final Plots
        if not times: return
        print("\nSimulation ended. Generating plots showing DRIFT...")
        fig, axs = plt.subplots(3, 2, figsize=(15, 12))
        axs[0, 0].plot(times, vel_true_x, label='True Vx'); axs[0, 0].plot(times, vel_est_x, '--', label='Drifted Vx'); axs[0, 0].set_title('Vx (Showing Drift)'); axs[0, 0].legend(); axs[0, 0].grid(True)
        axs[0, 1].plot(times, vel_true_y, label='True Vy'); axs[0, 1].plot(times, vel_est_y, '--', label='Drifted Vy'); axs[0, 1].set_title('Vy (Showing Drift)'); axs[0, 1].legend(); axs[0, 1].grid(True)
        axs[1, 0].plot(times, np.abs(np.array(vel_true_x)-np.array(vel_est_x)), label='Vx Error'); axs[1, 0].set_title('Velocity Error Magnitude'); axs[1, 0].legend(); axs[1, 0].grid(True)
        axs[1, 1].plot(times, roll_true, label='True Roll'); axs[1, 1].plot(times, roll_est, '--', label='Drifted Roll'); axs[1, 1].set_title('Roll Drift'); axs[1, 1].legend(); axs[1, 1].grid(True)
        axs[2, 0].plot(times, pitch_true, label='True Pitch'); axs[2, 0].plot(times, pitch_est, '--', label='Drifted Pitch'); axs[2, 0].set_title('Pitch Drift'); axs[2, 0].legend(); axs[2, 0].grid(True)
        axs[2, 1].plot(times, yaw_true, label='True Yaw'); axs[2, 1].plot(times, yaw_est, '--', label='Drifted Yaw'); axs[2, 1].set_title('Yaw Drift'); axs[2, 1].legend(); axs[2, 1].grid(True)
        plt.tight_layout()
        plt.savefig('mahony_drift_analysis.png')
        print("Drift analysis plot saved as 'mahony_drift_analysis.png'.")
        plt.show()

if __name__ == "__main__":
    main()
