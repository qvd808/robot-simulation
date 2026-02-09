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
        ("q0", ctypes.c_float), ("q1", ctypes.c_float), 
        ("q2", ctypes.c_float), ("q3", ctypes.c_float),
    ]

class Vector3(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float), ("y", ctypes.c_float), ("z", ctypes.c_float),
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
        ("roll", ctypes.c_float), ("pitch", ctypes.c_float), ("yaw", ctypes.c_float),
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
        ("accel", Vector3), ("gyro", Vector3),
        ("temperature", ctypes.c_float), ("timestamp", ctypes.c_uint32),
    ]

class SensorBoard(ctypes.Structure):
    _fields_ = [("dummy", ctypes.c_int)]

# --- Function Prototypes ---

if lib:
    # Sensor Board / Hardware Mock Functions
    lib.sensor_board_init.argtypes = []
    lib.sensor_board_init.restype = ctypes.POINTER(SensorBoard)

    lib.set_sim_accel.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.set_sim_accel.restype = None

    lib.set_sim_gyro.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.set_sim_gyro.restype = None

    # Sensor Fusion Functions
    lib.mahony_init.argtypes = [ctypes.POINTER(MahonyFilter), ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.mahony_init.restype = ctypes.c_int8

    lib.get_attitude.argtypes = [ctypes.POINTER(SensorBoard), ctypes.POINTER(MahonyFilter), ctypes.POINTER(Attitude)]
    lib.get_attitude.restype = ctypes.c_int8

def init_filter(sample_freq=208.0, kp=2.0, ki=0.1):
    filter_inst = MahonyFilter()
    if lib:
        res = lib.mahony_init(ctypes.byref(filter_inst), sample_freq, kp, ki)
        if res != 0:
            raise RuntimeError("Failed to initialize Mahony filter")
    return filter_inst

def sensor_init():
    if lib:
        return lib.sensor_board_init()
    return None

def set_hardware_data(ax, ay, az, gx, gy, gz):
    if lib:
        lib.set_sim_accel(ax, ay, az)
        lib.set_sim_gyro(gx, gy, gz)

def run_firmware_cycle(sensor_ptr, filter_inst, attitude_inst):
    if lib:
        return lib.get_attitude(sensor_ptr, ctypes.byref(filter_inst), ctypes.byref(attitude_inst))
    return -1

if __name__ == "__main__":
    print("Testing Firmware-Style FFI Interface...")
    f = init_filter()
    s = sensor_init()
    att = Attitude()
    
    # Push fake hardware data
    set_hardware_data(0, 0, 9.81, 0, 0, 0)
    
    # Run the cycle exactly as the firmware would
    res = run_firmware_cycle(s, f, att)
    
    print(f"Update Result: {res}")
    print(f"Attitude (Roll/Pitch/Yaw): {att.euler_deg.roll:.2f}, {att.euler_deg.pitch:.2f}, {att.euler_deg.yaw:.2f}")
