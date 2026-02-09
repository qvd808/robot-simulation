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

class RotationMatrix(ctypes.Structure):
    _fields_ = [
        ("matrix", (ctypes.c_float * 3) * 3),
    ]

class XLData(ctypes.Structure):
    _fields_ = [
        ("world_xl", Vector3),
        ("linear_xl", Vector3),
    ]

class Kinematics(ctypes.Structure):
    _fields_ = [
        ("v_world", Vector3),
        ("xl_prev", Vector3),
        ("flag", ctypes.c_int),
    ]

# --- Function Prototypes ---

if lib:
    # Mahony Filter Functions
    lib.mahony_init.argtypes = [ctypes.POINTER(MahonyFilter), ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mahony_init.restype = ctypes.c_int8

    lib.mahony_update_imu.argtypes = [
        ctypes.POINTER(MahonyFilter), 
        ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, 
        ctypes.POINTER(Attitude)
    ]
    lib.mahony_update_imu.restype = ctypes.c_int8

    # Kinematics Functions
    lib.quat_to_rotation.argtypes = [ctypes.POINTER(MahonyFilter), ctypes.POINTER(RotationMatrix)]
    lib.quat_to_rotation.restype = None

    lib.body_to_world_xl.argtypes = [ctypes.POINTER(IMUData), ctypes.POINTER(XLData), ctypes.POINTER(RotationMatrix)]
    lib.body_to_world_xl.restype = None

    lib.world_to_linear_xl.argtypes = [ctypes.POINTER(Attitude), ctypes.POINTER(XLData)]
    lib.world_to_linear_xl.restype = None

    lib.kin_update.argtypes = [ctypes.POINTER(Kinematics), Vector3, ctypes.c_float]
    lib.kin_update.restype = None

def init_filter(sample_freq=208.0, kp=2.0, ki=0.3):
    filter_inst = MahonyFilter()
    if lib:
        res = lib.mahony_init(ctypes.byref(filter_inst), sample_freq, kp, ki)
        if res != 0:
            raise RuntimeError("Failed to initialize Mahony filter")
    else:
        # Mock initialization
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

def compute_velocity(filter_inst, kin_inst, imu_data, attitude, dt):
    """Note: imu_data and attitude should be the FFI structs"""
    if not lib:
        return
    
    rot_matrix = RotationMatrix()
    xl_data = XLData()
    
    lib.quat_to_rotation(ctypes.byref(filter_inst), ctypes.byref(rot_matrix))
    lib.body_to_world_xl(ctypes.byref(imu_data), ctypes.byref(xl_data), ctypes.byref(rot_matrix))
    lib.world_to_linear_xl(ctypes.byref(attitude), ctypes.byref(xl_data))
    lib.kin_update(ctypes.byref(kin_inst), xl_data.linear_xl, dt)

if __name__ == "__main__":
    # Small test sequence
    print("Testing Mahony FFI Wrapper with Kinematics...")
    f = init_filter()
    k = Kinematics()
    
    # Simulate a steady state (gravity on Z-axis)
    # 9.80665 is the value used in C code
    gx, gy, gz = 0.0, 0.0, 0.0
    ax, ay, az = 0.0, 0.0, 9.80665
    
    att = update_filter(f, gx, gy, gz, ax, ay, az)
    
    # Prepare IMUData for velocity calculation
    imu = IMUData()
    imu.accel = Vector3(ax, ay, az)
    imu.gyro = Vector3(gx, gy, gz)
    
    compute_velocity(f, k, imu, att, 0.01)
    
    print(f"Updated Attitude (Euler Degrees):")
    print(f"  Roll:  {att.euler_deg.roll:.2f}")
    print(f"  Pitch: {att.euler_deg.pitch:.2f}")
    print(f"  Yaw:   {att.euler_deg.yaw:.2f}")
    print(f"Estimated Velocity:")
    print(f"  Vx: {k.v_world.x:.4f}, Vy: {k.v_world.y:.4f}, Vz: {k.v_world.z:.4f}")
