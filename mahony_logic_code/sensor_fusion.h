
#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include "sensor_board.h"
#include <math.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEG_TO_RAD (0.017453292519943295f)
#define RAD_TO_DEG (57.29577951308232f)
#define MAHONY_SAMPLE_FREQ (208.0f) // Match ODR

#define DEFAULT_KP (2.0f)            // Proportional gain
#define DEFAULT_KI (0.3f)           // Integral gain
#define GRAVITY_MAGNITUDE (9.80665f) // Standard gravity

/**
 * @brief Quaternion structure for attitude representation
 */
typedef struct {
  float q0, q1, q2, q3;
} quaternion_t;

/**
 * @brief
 */
typedef struct {
  float roll;
  float pitch;
  float yaw;
} euler_angles_t;

typedef struct {
  float x, y, z;
} vector3_t;

typedef struct {
  quaternion_t q;
  vector3_t integral_fb; // Integral feedback terms
  float sample_period;   // Sample period (1/frequency)
  float kp;              // Proportional gain
  float ki;              // Integral gain
  uint32_t last_update;  // Last update timestamp (optional)
  bool initialized;      // Initialization flag
} mahony_filter_t;

typedef struct {
  vector3_t accel;    // Accelerometer data (m)
  vector3_t gyro;     // Gyroscope data (rad)
  float temperature;  // Temperature
  uint32_t timestamp; // Timestamp of measurement
} imu_data_t;

typedef struct {
  quaternion_t quaternion;  // Attitude quaternion
  euler_angles_t euler;     // Euler angles (radians)
  euler_angles_t euler_deg; // Euler angles (degrees)
  vector3_t gravity_vector; // Estimated gravity vector in body frame
} attitude_t;

// Rotation Matrix, 3x3 matrix
typedef struct {
  float matrix[3][3];
} rotation_matrix_t;

// World frame data
typedef struct {
  vector3_t world_xl;
  vector3_t linear_xl;
} xl_data_t;

typedef struct {
  vector3_t v_world; // Current velocity
  vector3_t xl_prev; // Previous linear acceleration
  int flag;          // Flag for if first sample processed
} kinematics_t;
// Function prototypes

/**
 * @brief Initialize the Mahony filter
 * @param[out] filter Pointer to Mahony filter structure
 * @param[in] sample_freq Sample frequency in Hz
 * @param[in] kp Proportional gain (typically 1.0-5.0)
 * @param[in] ki Integral gain (typically 0.0-0.1)
 * @return 0 on success, negative on error
 */
int8_t mahony_init(mahony_filter_t *filter, float sample_freq, float kp,
                   float ki);

/**
 * @brief Update the Mahony filter with new IMU data
 * @param[in,out] filter Pointer to Mahony filter structure
 * @param[in] imu_data Pointer to IMU data structure
 * @param[out] attitude Pointer to output attitude structure
 * @return 0 on success, negative on error
 */
int8_t mahony_update(mahony_filter_t *filter, const imu_data_t *imu_data,
                     attitude_t *attitude);

/**
 * @brief Update filter with accelerometer and gyroscope data directly
 * @param[in,out] filter Pointer to Mahony filter structure
 * @param[in] gx Gyroscope X-axis (rad/s)
 * @param[in] gy Gyroscope Y-axis (rad/s)
 * @param[in] gz Gyroscope Z-axis (rad/s)
 * @param[in] ax Accelerometer X-axis (m)
 * @param[in] ay Accelerometer Y-axis (m)
 * @param[in] az Accelerometer Z-axis (m)
 * @param[out] attitude Pointer to output attitude
 * @return 0 on success, negative on error
 */
int8_t mahony_update_imu(mahony_filter_t *filter, float gx, float gy, float gz,
                         float ax, float ay, float az, attitude_t *attitude);

/**
 * @brief Get current attitude from sensor board
 * @param[in] sensor Pointer to sensor board structure
 * @param[in,out] filter Pointer to Mahony filter structure
 * @param[out] attitude Pointer to output attitude structure
 * @return 0 on success, negative on error
 */
int8_t get_attitude(sensor_board_t *sensor, mahony_filter_t *filter,
                    attitude_t *attitude);

/**
 * @brief Reset the Mahony filter to initial state
 * @param[in,out] filter Pointer to Mahony filter structure
 */
void mahony_reset(mahony_filter_t *filter);

/**
 * @brief Set filter gains
 * @param[in,out] filter Pointer to Mahony filter structure
 * @param[in] kp Proportional gain
 * @param[in] ki Integral gain
 */
void mahony_set_gains(mahony_filter_t *filter, float kp, float ki);

// Utility functions

/**
 * @brief Convert quaternion to Euler angles
 * @param[in] q Pointer to quaternion
 * @param[out] euler Pointer to Euler angles structure
 */
void quaternion_to_euler(const quaternion_t *q, euler_angles_t *euler);

/**
 * @brief Normalize a quaternion
 * @param[in,out] q Pointer to quaternion to normalize
 */
void quaternion_normalize(quaternion_t *q);

/**
 * @brief Normalize a 3D vector
 * @param[in,out] v Pointer to vector to normalize
 * @return Modified inplace vector to be normalize
 */
void vector3_normalize(vector3_t *v);

/**
 * @brief Compute dot product of two 3D vectors
 * @param[in] a First vector
 * @param[in] b Second vector
 * @return Dot product
 */
float vector3_dot(const vector3_t *a, const vector3_t *b);

/**
 * @brief Compute cross product of two 3D vectors
 * @param[in] a First vector
 * @param[in] b Second vector
 * @param[out] result Cross product result
 */
void vector3_cross(const vector3_t *a, const vector3_t *b, vector3_t *result);

/**
 * @brief Fast inverse square root (Quake algorithm optimized for ARM)
 * @param[in] x Input value
 * @return 1/sqrt(x)
 */
float fast_inv_sqrt(float x);

/**
 * @brief Converts the output quaternion of the Mahony filter to rotation
 * matrix, used on body acceleration to get world acceleration
 * @param filter The Mahony filter used, contains the output quaternion
 * @param R The rotation matrix
 * @return rotation_matrix_t
 */
void quat_to_rotation(mahony_filter_t *filter, rotation_matrix_t *R);

/**
 * @brief Multiply the 3x3 matrix with a vector
 * @param R 3x3 matrix rotation matrix
 * @param v Vector is be multipled with the roation matrix
 * @param result
 */
void matrix_multiply_vec3(rotation_matrix_t *R, vector3_t *v,
                          vector3_t *result);

/**
 * @brief Takes the difference of the two vectors
 * @param a LHS of the subtraction operator
 * @param b RHS of the subtraction operator
 * @param result is the difference of the two vectors
 */
void vec3_sub(vector3_t *a, vector3_t *b, vector3_t *result);

/**
 * @brief Converts the acceleration in the world frame to linear velocity
 * Subtracts the gravity vector from the world frame acceleration
 * @param a Is the attitude struct, contains the gravity vector
 * @param w Is the struct containing linear acceleration and world acceleration
 */
void world_to_linear_xl(attitude_t *a, xl_data_t *w);

/**
 * @brief Converts the body frame acceleration to the world frame acceleration
 * @param data The acceleration in the body frame
 * @param w The xl_data struct, stores world and linear accelerations
 * @param R Rotation matrix from body to world frame
 */
void body_to_world_xl(imu_data_t *data, xl_data_t *w, rotation_matrix_t *R);

/**
 * @brief Scales a vector
 * @param a The vector to be scaled
 * @param s float constant to scale the vector by
 * @return The scaled vector
 */
vector3_t vec3_scale(vector3_t a, float s);

/**
 * @brief Addes two vectors together
 * @param a First vector
 * @param b Second vector
 * @return Sum of the two vectors
 */
vector3_t vec3_add(vector3_t a, vector3_t b);

/**
 * @brief Updates the linear velocity of the robot
 * Uses trapezoidal integration
 * @param k Struct thats holds the kinematics variables
 * @param xl_linear Linear acceleartion of the robot in world frame
 * @param dt Is related to sampling rate, for example is 0.01f for 100Hz sample
 * rate.
 */
void kin_update(kinematics_t *k, vector3_t xl_linear, float dt);

#ifdef __cplusplus
}
#endif

#endif // SENSOR_FUSION_H
