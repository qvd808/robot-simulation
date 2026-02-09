import ctypes
import os
import platform

# Load the shared library
lib_path = os.path.join(os.path.dirname(__file__), 'mahony_logic_code', 'libsensor_fusion.so')
if platform.system() == "Windows":
    lib_path = os.path.join(os.path.dirname(__file__), 'mahony_logic_code', 'libsensor_fusion.dll')

try:
    lib = ctypes.CDLL(lib_path)
except OSError as e:
    print(f"Error: Could not load library at {lib_path}. Please compile it first.")
    print(e)
    lib = None

# --- Struct Definitions ---

class Quaternion(ctypes.Structure):
    _fields_ = [
        ("q0", ctypes.c_float),
        ("q1", ctypes.c_float),
        ("q2", ctypes.c_float),
        ("q3", ctypes.c_float),
    ]

class Vector3(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
    ]

class MahonyFilter(ctypes.Structure):
    _fields_ = [
        ("q", Quaternion),
        ("integral_fb", Vector3),
        ("sample_period", ctypes.c_float),
        ("kp", ctypes.c_float),
        ("ki", ctypes.c_float),
        ("last_update", ctypes.c_uint32),
        ("initialized", ctypes.c_bool),
    ]

class EulerAngles(ctypes.Structure):
    _fields_ = [
        ("roll", ctypes.c_float),
        ("pitch", ctypes.c_float),
        ("yaw", ctypes.c_float),
    ]

class Attitude(ctypes.Structure):
    _fields_ = [
        ("quaternion", Quaternion),
        ("euler", EulerAngles),
        ("euler_deg", EulerAngles),
        ("gravity_vector", Vector3),
    ]

class IMUData(ctypes.Structure):
    _fields_ = [
        ("accel", Vector3),
        ("gyro", Vector3),
        ("temperature", ctypes.c_float),
        ("timestamp", ctypes.c_uint32),
    ]

# --- Function Prototypes ---

if lib:
    lib.mahony_init.argtypes = [ctypes.POINTER(MahonyFilter), ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mahony_init.restype = ctypes.c_int8

    lib.mahony_update_imu.argtypes = [
        ctypes.POINTER(MahonyFilter), 
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, 
        ctypes.POINTER(Attitude)
    ]
    lib.mahony_update_imu.restype = ctypes.c_int8

def init_filter(sample_freq=208.0, kp=2.0, ki=0.3):
    filter_inst = MahonyFilter()
    if lib:
        res = lib.mahony_init(ctypes.byref(filter_inst), sample_freq, kp, ki)
        if res != 0:
            raise RuntimeError("Failed to initialize Mahony filter")
    else:
        # Mock initialization for testing without compiled lib
        filter_inst.q.q0 = 1.0
        filter_inst.sample_period = 1.0 / sample_freq
        filter_inst.kp = kp
        filter_inst.ki = ki
        filter_inst.initialized = True
    return filter_inst

def update_filter(filter_inst, gx, gy, gz, ax, ay, az):
    attitude = Attitude()
    if lib:
        res = lib.mahony_update_imu(
            ctypes.byref(filter_inst), 
            gx, gy, gz, 
            ax, ay, az, 
            ctypes.byref(attitude)
        )
        if res != 0:
            raise RuntimeError("Failed to update Mahony filter")
    return attitude

if __name__ == "__main__":
    # Small test sequence
    print("Testing Mahony FFI Wrapper...")
    f = init_filter()
    print(f"Initial state: q0={f.q.q0:.4f}, kp={f.kp:.2f}, ki={f.ki:.2f}")
    
    # Simulate a steady state (gravity on Z-axis)
    att = update_filter(f, 0, 0, 0, 0, 0, 9.81)
    
    print(f"Updated Attitude (Euler Degrees):")
    print(f"  Roll:  {att.euler_deg.roll:.2f}")
    print(f"  Pitch: {att.euler_deg.pitch:.2f}")
    print(f"  Yaw:   {att.euler_deg.yaw:.2f}")
    print(f"  Quat:  (q0={att.quaternion.q0:.4f}, q1={att.quaternion.q1:.4f}, q2={att.quaternion.q2:.4f}, q3={att.quaternion.q3:.4f})")
