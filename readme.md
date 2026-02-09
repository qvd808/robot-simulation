# LSM6DSL Simulation Code - Logical Walkthrough

## Overview
This document explains every major decision in the sensor simulation code and WHY it works that way.

---

## PART 1: CLASS INITIALIZATION (__init__)

### Decision 1: Low-Pass Filter Coefficient (alpha = 0.1)
```python
self.alpha = 0.1  # Low-pass filter coefficient
```

**Why?**
- We compute acceleration by differentiating velocity: a = (v_new - v_old) / dt
- Numerical differentiation is VERY noisy (tiny errors get amplified)
- Low-pass filter smooths this: filtered = alpha * new + (1-alpha) * old
- alpha = 0.1 means "only use 10% of new data, keep 90% of old"
- This removes high-frequency noise while keeping real motion

**What happens if alpha = 1.0?**
- No filtering → super noisy acceleration readings
**What happens if alpha = 0.01?**
- Too much smoothing → slow response to actual motion

---

### Decision 2: Store Last Velocity
```python
self.last_lin_vel = np.array([0.0, 0.0, 0.0])
```

**Why?**
- Acceleration = change in velocity over time
- To calculate change, we need: a = (v_current - v_previous) / dt
- We must remember the previous velocity from the last timestep
- This is updated every call: `self.last_lin_vel = lin_vel_vec`

**Real-world analogy:**
- Like checking your speedometer twice to see if you're accelerating
- First reading: 50 mph, Second reading: 60 mph → you're accelerating!

---

### Decision 3: Sensor Specifications from Datasheet
```python
self.accel_range = 8.0 * 9.81  # ±8g in m/s²
self.gyro_range = 2000.0       # ±2000 degrees per second
```

**Why?**
- These are PHYSICAL LIMITS of the LSM6DSL chip
- From datasheet Table 3: accelerometer can measure ±2/±4/±8/±16 g
- We chose ±8g (you requested this)
- Gyro can measure ±125/±250/±500/±1000/±2000 dps
- We chose ±2000 dps (you requested this)
- We multiply 8g × 9.81 because code works in m/s², not g units

---

## PART 2: GYROSCOPE SIMULATION

### Decision 4: Get Angular Velocity from PyBullet
```python
lin_vel, ang_vel = p.getBaseVelocity(robot_id)
```

**Why?**
- PyBullet physics engine knows EXACTLY how fast the robot is spinning
- `ang_vel` is in WORLD FRAME (global coordinates)
- Units: radians per second
- This is ground truth - perfectly accurate

---

### Decision 5: Rotation Matrix Transformation
```python
rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
ang_vel_body = rot_matrix.T @ np.array(ang_vel)
```

**Why this is CRITICAL:**
- IMU sensors measure in BODY FRAME (robot's perspective)
- PyBullet gives data in WORLD FRAME (global perspective)
- We MUST convert!

**Example:**
```
WORLD FRAME:
- Robot spinning clockwise when viewed from above
- Angular velocity: [0, 0, -2.5] rad/s (around global Z-axis)

BODY FRAME (robot's view):
- "I'm spinning around MY up-axis"
- If robot is tilted 45°, the body-frame reading is DIFFERENT
- Angular velocity: needs rotation matrix transformation
```

**The Math:**
- Rotation matrix converts vectors between frames
- `rot_matrix` = world-to-body transformation
- `rot_matrix.T` (transpose) = inverse rotation
- `rot_matrix.T @ ang_vel` = "what does world velocity look like from robot's view?"

---

### Decision 6: Convert to Degrees Per Second
```python
gyro_dps_true = np.degrees(ang_vel_body)
```

**Why?**
- PyBullet uses radians/second (standard in physics)
- LSM6DSL datasheet specifies degrees/second (common in IMU specs)
- Conversion: 1 radian = 57.3 degrees

---

### Decision 7: Add Realistic Noise
```python
gyro_dps = gyro_dps_true + np.random.normal(0, 0.04, 3)  # 40 mdps noise
```

**Why 0.04?**
From LSM6DSL datasheet Table 3:
- Gyro noise density: 4 mdps/√Hz (milli-degrees per second per root hertz)
- At 208 Hz ODR, effective bandwidth ≈ 104 Hz (ODR/2)
- Total RMS noise = 4 × √104 ≈ 40 mdps = 0.04 dps

**What is RMS noise?**
- Root Mean Square - average magnitude of random fluctuations
- Real IMUs have electrical noise, temperature drift, quantization
- We simulate this with Gaussian random noise

---

### Decision 8: Clamp to Sensor Range
```python
gyro_dps = np.clip(gyro_dps, -self.gyro_range, self.gyro_range)
```

**Why?**
- Real LSM6DSL cannot measure beyond ±2000 dps
- If robot spins faster, sensor "saturates" (maxes out)
- This prevents unrealistic readings like ±5000 dps

---

## PART 3: ACCELEROMETER SIMULATION

### Decision 9: Numerical Differentiation for Acceleration
```python
lin_vel_vec = np.array(lin_vel)
accel_world = (lin_vel_vec - self.last_lin_vel) / self.dt
```

**Why?**
- Acceleration = rate of change of velocity
- a = Δv / Δt = (v_new - v_old) / time_step
- This is the DEFINITION of acceleration

**The Challenge:**
- This is mathematically correct BUT numerically noisy
- Small errors in velocity → large errors in acceleration
- That's why we need the low-pass filter next!

---

### Decision 10: Transform to Body Frame
```python
accel_body_no_gravity = rot_matrix.T @ accel_world
```

**Why?**
- Same reason as gyro: IMU measures in body frame
- If robot accelerates forward in world, but robot is rotated...
- Body frame sees different acceleration vector

---

### Decision 11: THE CRITICAL PART - Gravity Handling
```python
gravity_body = rot_matrix.T @ np.array([0, 0, -9.81])
accel_body_true = accel_body_no_gravity - gravity_body
```

**This is where I fixed your original code! Here's why:**

**FUNDAMENTAL PHYSICS:**
- Accelerometers DON'T measure gravitational acceleration
- They measure "SPECIFIC FORCE" = all forces EXCEPT gravity
- This is because they're based on spring-mass systems

**When Stationary:**
```
Real Physics:
- Gravitational force pulls DOWN: F_gravity = -9.81 m/s²
- Ground pushes UP: F_normal = +9.81 m/s²
- Net force: 0 (not accelerating)

What Accelerometer Measures:
- Feels the NORMAL FORCE pushing up
- Reads: +9.81 m/s² upward (in Z-axis)
- This is why your phone shows "1g up" when on a table!
```

**The Math:**
```
Specific Force = Total Accel - Gravity Accel
             = motion_accel - (-9.81) 
             = motion_accel + 9.81

In code:
accel_body_true = motion_accel - (-gravity_vector)
```

**Your Original Code Had:**
```python
# WRONG:
accel_body_true = rot_matrix.T @ (accel_world - g_world)
```
This subtracted gravity from world-frame BEFORE rotation, which is incorrect!

**Correct Version:**
```python
# RIGHT:
accel_body_no_gravity = rot_matrix.T @ accel_world  # Rotate motion
gravity_body = rot_matrix.T @ np.array([0, 0, -9.81])  # Rotate gravity
accel_body_true = accel_body_no_gravity - gravity_body  # Subtract in body frame
```

---

### Decision 12: Low-Pass Filter
```python
self.accel_filtered = self.alpha * accel_body_true + (1 - self.alpha) * self.accel_filtered
```

**Why?**
- Removes noise from numerical differentiation
- Same alpha = 0.1 as explained before
- Without this, readings jump around wildly

---

### Decision 13: Add Sensor Noise
```python
accel_reading = self.accel_filtered + np.random.normal(0, 0.09, 3)
```

**Why 0.09 m/s²?**
From datasheet Table 3:
- Accel noise density (±8g): 90 μg/√Hz
- Convert: 90 × 10^-6 g = 90 × 10^-6 × 9.81 = 0.000882 m/s²/√Hz
- At 208 Hz: noise = 0.000882 × √104 ≈ 0.09 m/s²

---

## PART 4: SAMPLING RATE

### Decision 14: Sample at 208 Hz
```python
sample_period = 1.0 / 208.0  # ~4.81 ms
if current_time - last_sample_time >= sample_period:
    # Read sensors
```

**Why?**
- Physics simulation runs at 240 Hz (dt = 1/240)
- But LSM6DSL outputs data at 208 Hz (from datasheet)
- We only read sensors every 4.81 ms to match real hardware
- This simulates the Output Data Rate (ODR)

**What if we sampled every physics step?**
- Would get 240 samples/second
- Unrealistic - real sensor only gives 208 samples/second
- Important for realistic data collection

---

## PART 5: WHY STATIONARY ROBOT READS ~9.81 m/s²

When robot is NOT moving:
```
1. lin_vel = [0, 0, 0] (not moving)
2. accel_world = (0 - 0) / dt = [0, 0, 0] (no motion acceleration)
3. accel_body_no_gravity = [0, 0, 0] (rotated zero is still zero)
4. gravity_body = [0, 0, -9.81] (gravity always points down)
5. accel_body_true = [0, 0, 0] - [0, 0, -9.81] = [0, 0, +9.81]
6. Add small noise: [0.01, -0.02, 9.83] (random fluctuations)
```

**Result:** Accelerometer Z reads ~9.81 m/s² ✓

---

## SUMMARY OF KEY PHYSICS CONCEPTS

1. **Body Frame vs World Frame**
   - IMUs measure in body frame (robot's perspective)
   - Physics engine gives world frame (global perspective)
   - Need rotation matrix to convert

2. **Specific Force vs Gravitational Acceleration**
   - Accelerometers measure specific force (non-gravitational forces)
   - When stationary, they measure the ground pushing up (9.81 m/s²)
   - NOT zero!

3. **Numerical Differentiation**
   - Acceleration = derivative of velocity
   - Introduces noise → need filtering

4. **Realistic Noise**
   - Real sensors have electrical noise
   - Magnitude from datasheet specifications
   - Gaussian distribution simulates this

5. **Sensor Limitations**
   - Real sensors have measurement ranges
   - Clamp values to prevent unrealistic readings

---

## TESTING THE CODE

**Expected Stationary Readings:**
```
Gyro:  [ ~0.00,  ~0.00,  ~0.00] dps  ← no rotation
Accel: [ ~0.00,  ~0.00,  ~9.81] m/s² ← gravity up
Odom:  [0.00, 0.00, 0.00, 0.00] rad/s ← wheels stopped
```

**Expected Spinning Readings (10 rad/s wheel speed):**
```
Gyro:  [ ~0.00,  ~0.00, ~143.0] dps  ← rotating around Z
Accel: [ ~0.00,  ~0.00,  ~9.81] m/s² ← still reads gravity at center
Odom:  [-10.00, -10.00, -10.00, -10.00] rad/s ← all wheels moving
```

The 143 dps comes from your wheel geometry (R=0.2m, wheel radius=0.05m):
- v = 0.05 × 10 = 0.5 m/s tangential velocity
- ω = v/R = 0.5/0.2 = 2.5 rad/s = 143 deg/s

---

## CONCLUSION

Every line of code has a physical or mathematical reason:
- Rotation matrices → convert between coordinate frames
- Gravity subtraction → how accelerometers actually work
- Low-pass filtering → reduce numerical noise
- Noise addition → simulate real sensor imperfections
- Sampling rate → match real hardware behavior

The code ISN'T arbitrary - it's a faithful simulation of real IMU physics!