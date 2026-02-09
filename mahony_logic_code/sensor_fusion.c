#include "sensor_fusion.h"
#include "logging.h"
#include "sensor_board.h"
#include "uart.h"
#include <stdbool.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
static kinematics_t k;

/**************************************PRIVATE
 * FUNCTION*************************** */
void apply_proportional_correction(float *gx, float *gy,
                                                 float *gz,
                                                 const vector3_t *error,
                                                 float kp);

void apply_integral_correction(mahony_filter_t *filter,
                                             const vector3_t *error, float *gx,
                                             float *gy, float *gz);

void integrate_quaternion(mahony_filter_t *filter, float gx,
                                        float gy, float gz);

static vector3_t calculate_half_gravity_vector(quaternion_t q);

/*********************************PUBLIC
 * FUNCTION********************************* */

int8_t mahony_init(mahony_filter_t *filter, float sample_freq, float kp,
                   float ki) {
  if (filter == NULL || sample_freq <= 0.0f) {

    delay_ms(100000);
    return -1;
  }

  filter->q.q0 = 1.0f;
  filter->q.q1 = 0.0f;
  filter->q.q2 = 0.0f;
  filter->q.q3 = 0.0f;

  filter->integral_fb.x = 0.0f;
  filter->integral_fb.y = 0.0f;
  filter->integral_fb.z = 0.0f;

  filter->sample_period = 1.0f / sample_freq;
  // Set gains with defaults if out of range
  filter->kp = kp > 0.0f ? kp : DEFAULT_KP;
  // Set gains with defaults if out of range
  filter->ki = ki >= 0.0f ? ki : DEFAULT_KI;
  filter->last_update = 0;
  filter->initialized = true;

  delay_ms(1000);

  return 0;
}

int8_t mahony_update(mahony_filter_t *filter, const imu_data_t *imu_data,
                     attitude_t *attitude) {

  // LOG("inside mahony update function");

  // if (imu_data==NULL){
  //   LOG("imu data null");
  // }

  //   if (filter==NULL){
  //   LOG("filter null");
  // }


  // if (attitude==NULL){
  //   LOG("attitude null");
  // }
  //   LOGh(filter->kp);
  // LOGh(filter->ki);
  
  // LOG("imu data: ");
  //     LOGh(imu_data->accel.x);
  //     LOGh(imu_data->accel.y);
  //     LOGh(imu_data->accel.z);

        

  //     LOGh(imu_data->gyro.x);
  //     LOGh(imu_data->gyro.y);
  //     LOGh(imu_data->gyro.z);

  //     LOG("filter data");

  // LOGh(filter->ki);
  








  if (filter == NULL || imu_data == NULL || attitude == NULL ||
      !filter->initialized) {

        LOG("filter null");
    return -1;
  }



  return mahony_update_imu(filter, imu_data->gyro.x, imu_data->gyro.y,
                           imu_data->gyro.z, imu_data->accel.x,
                           imu_data->accel.y, imu_data->accel.z, attitude);
}

// TODO: optimize inv sqrt with fast method
// Need to test accuracy vs performance tradeoff
// Not sure if algorithm is 100% correct

int8_t mahony_update_imu(mahony_filter_t *filter, float gx, float gy, float gz,
                         float ax, float ay, float az, attitude_t *attitude) {

  if (filter == NULL || attitude == NULL || !filter->initialized) {
    return -1;
  }

  vector3_t accel_vec = {ax, ay, az};

  // Only apply correction if we have valid accelerometer data
  if (!((accel_vec.x == 0.0f) && (accel_vec.y == 0.0f) &&
        (accel_vec.z == 0.0f))) {

    // Normalize accelerometer measurement
    vector3_normalize(&accel_vec);

    // Calculate half gravity vector (estimated from quaternion)
    vector3_t half_gravity = calculate_half_gravity_vector(filter->q);

    // Calculate error (in-place cross product)
    vector3_t half_error_term;
    vector3_cross(&accel_vec, &half_gravity, &half_error_term);

    half_error_term.x *= 2.0f;
    half_error_term.y *= 2.0f;
    half_error_term.z *= 2.0f;

    // Apply integral correction
    apply_integral_correction(filter, &half_error_term, &gx, &gy, &gz);

    // Apply proportional correction
    apply_proportional_correction(&gx, &gy, &gz, &half_error_term, filter->kp);
  }

  // Scale gyro rates by half sample period
  gx *= 0.5f * filter->sample_period;
  gy *= 0.5f * filter->sample_period;
  gz *= 0.5f * filter->sample_period;

  // Integrate quaternion
  integrate_quaternion(filter, gx, gy, gz);

  // Normalize quaternion
  quaternion_normalize(&filter->q);

  // Populate output attitude
  attitude->quaternion = filter->q;
  quaternion_to_euler(&filter->q, &attitude->euler);

  attitude->euler_deg.roll = attitude->euler.roll * RAD_TO_DEG;
  attitude->euler_deg.pitch = attitude->euler.pitch * RAD_TO_DEG;
  attitude->euler_deg.yaw = attitude->euler.yaw * RAD_TO_DEG;

  // Calculate full gravity vector (reuse half_gravity calculation)
  // Reference mahony filter:
  // https://nitinjsanket.github.io/tutorials/attitudeest/mahony.html
  attitude->gravity_vector = calculate_half_gravity_vector(filter->q);
  attitude->gravity_vector.x *= 2.0f;
  attitude->gravity_vector.y *= 2.0f;
  attitude->gravity_vector.z *= 2.0f;



  // attitude->euler_deg.roll = 0;
  // attitude->euler_deg.pitch =0;
  // attitude->euler_deg.yaw =  0;

  // // Calculate full gravity vector (reuse half_gravity calculation)
  // // Reference mahony filter:
  // // https://nitinjsanket.github.io/tutorials/attitudeest/mahony.html
  // attitude->gravity_vector = calculate_half_gravity_vector(filter->q);
  // attitude->gravity_vector.x *=  0;
  // attitude->gravity_vector.y *=  0;
  // attitude->gravity_vector.z *=  0;

  return 0;
}

int8_t get_attitude(sensor_board_t *sensor, mahony_filter_t *filter,
                    attitude_t *attitude) {
  if (sensor == NULL || filter == NULL || attitude == NULL) {
    return -1;
  }

  imu_data_t imu_data;
  rotation_matrix_t R;
  xl_data_t xl_data;
  // kinematics_t k;
  char buffer[256];

  imu_data.accel.x = (float)xl_get_x(sensor);
  imu_data.accel.y = (float)xl_get_y(sensor);
  imu_data.accel.z = (float)xl_get_z(sensor);
  
  snprintf(buffer, sizeof(buffer),
           "accel x: %.6f | accel y: %.6f | accel z: %.6f\r\n\n",
           imu_data.accel.x, imu_data.accel.y, imu_data.accel.z);
  uart_transmit_string(UART0, buffer);

  imu_data.gyro.x = (float)gyr_get_x(sensor);
  imu_data.gyro.y = (float)gyr_get_y(sensor);
  imu_data.gyro.z = (float)gyr_get_z(sensor);

  snprintf(buffer, sizeof(buffer),
           "gyro x: %.6f | gyro y: %.6f | gyro z: %.6f\r\n",
           imu_data.gyro.x, imu_data.gyro.y, imu_data.gyro.z);
  uart_transmit_string(UART0, buffer);

  // Optional: read temperature
  // imu_data.temperature = (float)get_temp(sensor);
  imu_data.timestamp = 0; // Could add system tick counter here
  float dt = 1.0f / 208.0f;
  int8_t result = mahony_update(filter, &imu_data, attitude);
  quat_to_rotation(filter, &R);
  body_to_world_xl(&imu_data, &xl_data, &R);
  world_to_linear_xl(attitude, &xl_data);
  kin_update(&k, xl_data.linear_xl, dt);

    // Output attitude results
  snprintf(buffer, sizeof(buffer),
           "Roll: %.2f\u00b0 | Pitch: %.2f\u00b0 | Yaw: %.2f\u00b0\r\n",
           attitude->euler_deg.roll, attitude->euler_deg.pitch,
           attitude->euler_deg.yaw);
  uart_transmit_string(UART0, buffer);

  // Output velocity results
  snprintf(buffer, sizeof(buffer),
           "Velocity - X: %.3f | Y: %.3f | Z: %.3f m/s\r\n", k.v_world.x,
           k.v_world.y, k.v_world.z);
  uart_transmit_string(UART0, buffer);

  return result;
}

/**
 * @brief Reset the Mahony filter
 */
void mahony_reset(mahony_filter_t *filter) {
  if (filter == NULL) {
    return;
  }

  // Reset quaternion to identity
  filter->q.q0 = 1.0f;
  filter->q.q1 = 0.0f;
  filter->q.q2 = 0.0f;
  filter->q.q3 = 0.0f;

  // Reset integral terms
  filter->integral_fb.x = 0.0f;
  filter->integral_fb.y = 0.0f;
  filter->integral_fb.z = 0.0f;

  filter->last_update = 0;
}

/**
 * @brief Set filter gains
 */
void mahony_set_gains(mahony_filter_t *filter, float kp, float ki) {
  if (filter == NULL) {
    return;
  }

  filter->kp = kp > 0.0f ? kp : DEFAULT_KP;
  filter->ki = ki >= 0.0f ? ki : DEFAULT_KI;
}

/*********************************PRIVATE
 * FUNCTION****************************************************/
static vector3_t calculate_half_gravity_vector(quaternion_t q) {
  vector3_t res = {
      .x = q.q1 * q.q3 - q.q0 * q.q2,
      .y = q.q0 * q.q1 + q.q2 * q.q3,
      .z = q.q0 * q.q0 - 0.5f + q.q3 * q.q3,
  };

  return res;
}

void apply_proportional_correction(float *gx, float *gy,
                                                 float *gz,
                                                 const vector3_t *error,
                                                 float kp) {
  *gx += kp * error->x;
  *gy += kp * error->y;
  *gz += kp * error->z;
}

// Extracted function 2: Apply integral correction (inlined for zero overhead)
void apply_integral_correction(mahony_filter_t *filter,
                                             const vector3_t *error, float *gx,
                                             float *gy, float *gz) {
  if (filter->ki > 0.0f) {
    float ki_dt = filter->ki * filter->sample_period;
    filter->integral_fb.x += ki_dt * error->x;
    filter->integral_fb.y += ki_dt * error->y;
    filter->integral_fb.z += ki_dt * error->z;

    *gx += filter->integral_fb.x;
    *gy += filter->integral_fb.y;
    *gz += filter->integral_fb.z;
  } else {
    filter->integral_fb.x = 0.0f;
    filter->integral_fb.y = 0.0f;
    filter->integral_fb.z = 0.0f;
  }
}

void integrate_quaternion(mahony_filter_t *filter, float gx,
                                        float gy, float gz) {
  float qa = filter->q.q0;
  float qb = filter->q.q1;
  float qc = filter->q.q2;
  float qd = filter->q.q3;

  filter->q.q0 += (-qb * gx - qc * gy - qd * gz);
  filter->q.q1 += (qa * gx + qc * gz - qd * gy);
  filter->q.q2 += (qa * gy - qb * gz + qd * gx);
  filter->q.q3 += (qa * gz + qb * gy - qc * gx);
}

/********************************************MATH
 * HELPER*********************************************** */
void quaternion_to_euler(const quaternion_t *q, euler_angles_t *euler) {
  if (q == NULL || euler == NULL) {
    return;
  }

  // Roll (x-axis rotation)
  float sinr_cosp = 2.0f * (q->q0 * q->q1 + q->q2 * q->q3);
  float cosr_cosp = 1.0f - 2.0f * (q->q1 * q->q1 + q->q2 * q->q2);
  euler->roll = atan2f(sinr_cosp, cosr_cosp);

  // Pitch (y-axis rotation)
  float sinp = 2.0f * (q->q0 * q->q2 - q->q3 * q->q1);
  if (fabsf(sinp) >= 1.0f) {
    euler->pitch = copysignf(M_PI / 2.0f, sinp);
  } else {
    euler->pitch = asinf(sinp);
  }
  // Yaw (z-axis rotation)
  float siny_cosp = 2.0f * (q->q0 * q->q3 + q->q1 * q->q2);
  float cosy_cosp = 1.0f - 2.0f * (q->q2 * q->q2 + q->q3 * q->q3);
  euler->yaw = atan2f(siny_cosp, cosy_cosp);
}

void quaternion_normalize(quaternion_t *q) {
  if (q == NULL) {
    return;
  }

  float norm = fast_inv_sqrt(q->q0 * q->q0 + q->q1 * q->q1 + q->q2 * q->q2 +
                             q->q3 * q->q3);
  q->q0 *= norm;
  q->q1 *= norm;
  q->q2 *= norm;
  q->q3 *= norm;
}

void vector3_normalize(vector3_t *v) {
  if (v == NULL) {
    return;
  }

  float recipNorm = fast_inv_sqrt(v->x * v->x + v->y * v->y + v->z * v->z);

  v->x *= recipNorm;
  v->y *= recipNorm;
  v->z *= recipNorm;
}

float vector3_dot(const vector3_t *a, const vector3_t *b) {
  if (a == NULL || b == NULL) {
    return 0.0f;
  }

  return a->x * b->x + a->y * b->y + a->z * b->z;
}

void vector3_cross(const vector3_t *a, const vector3_t *b, vector3_t *result) {
  if (a == NULL || b == NULL || result == NULL) {
    return;
  }

  // Use temporary variables in case result overlaps with a or b
  float rx = a->y * b->z - a->z * b->y;
  float ry = a->z * b->x - a->x * b->z;
  float rz = a->x * b->y - a->y * b->x;

  result->x = rx;
  result->y = ry;
  result->z = rz;
}

float fast_inv_sqrt(float x) {

  if (x <= 0.0f) {
    return 0.0f;
  }
  return 1.0f / sqrtf(x);
}

/********************************************MATH
 * HELPER*********************************************** */

/**
 * @brief Converts the output quaternion of the Mahony filter to rotation
 * matrix, used on body acceleration to get world acceleration
 * @param filter The Mahony filter used, contains the output quaternion
 * @param R The rotation matrix
 * @return rotation_matrix_t
 */
void quat_to_rotation(mahony_filter_t *filter, rotation_matrix_t *R) {
  float w = filter->q.q0;
  float x = filter->q.q1;
  float y = filter->q.q2;
  float z = filter->q.q3;
  float xx = x * x;
  float yy = y * y;
  float zz = z * z;
  float xy = x * y;
  float wz = w * z;
  float xz = x * z;
  float wy = w * y;
  float yz = y * z;
  float wx = w * x;

  // First row of matrix
  R->matrix[0][0] = 1 - 2 * (yy + zz);
  R->matrix[0][1] = 2 * (xy - wz);
  R->matrix[0][2] = 2 * (xz + wy);
  // Second row of matrix
  R->matrix[1][0] = 2 * (xy + wz);
  R->matrix[1][1] = 1 - 2 * (xx + zz);
  R->matrix[1][2] = 2 * (yz - wx);
  // Third row of matrix
  R->matrix[2][0] = 2 * (xz - wy);
  R->matrix[2][1] = 2 * (yz + wx);
  R->matrix[2][2] = 1 - 2 * (xx + yy);
}

/**
 * @brief Multiply the 3x3 matrix with a vector
 * @param R 3x3 matrix rotation matrix
 * @param v Vector is be multipled with the roation matrix
 * @param result
 */
void matrix_multiply_vec3(rotation_matrix_t *R, vector3_t *v,
                          vector3_t *result) {
  result->x =
      R->matrix[0][0] * v->x + R->matrix[0][1] * v->y + R->matrix[0][2] * v->z;
  result->y =
      R->matrix[1][0] * v->x + R->matrix[1][1] * v->y + R->matrix[1][2] * v->z;
  result->z =
      R->matrix[2][0] * v->x + R->matrix[2][1] * v->y + R->matrix[2][2] * v->z;
}

/**
 * @brief Takes the difference of the two vectors
 * @param a LHS of the subtraction operator
 * @param b RHS of the subtraction operator
 * @param result is the difference of the two vectors
 */
void vec3_sub(vector3_t *a, vector3_t *b, vector3_t *result) {
  result->x = a->x - b->x;
  result->y = a->y - b->y;
  result->z = a->z - b->z;
}

/**
 * @brief Converts the acceleration in the world frame to linear velocity
 * Subtracts the gravity vector from the world frame acceleration
 * @param a Is the attitude struct, contains the gravity vector
 * @param w Is the struct containing linear acceleration and world acceleration
 */
#define GRAVITY 9.80665f

void world_to_linear_xl(attitude_t *a, xl_data_t *w) {
  (void)a; // unused now
  w->linear_xl.x = w->world_xl.x;
  w->linear_xl.y = w->world_xl.y;
  w->linear_xl.z = w->world_xl.z - GRAVITY;
}

/**
 * @brief Converts the body frame acceleration to the world frame acceleration
 * @param data The acceleration in the body frame
 * @param w The xl_data struct, stores world and linear accelerations
 * @param R Rotation matrix from body to world frame
 */
void body_to_world_xl(imu_data_t *data, xl_data_t *w, rotation_matrix_t *R) {
  matrix_multiply_vec3(R, &data->accel, &w->world_xl);
}

/**
 * @brief Scales a vector
 * @param a The vector to be scaled
 * @param s float constant to scale the vector by
 * @return The scaled vector
 */
vector3_t vec3_scale(vector3_t a, float s) {
  return (vector3_t){a.x * s, a.y * s, a.z * s};
}

/**
 * @brief Addes two vectors together
 * @param a First vector
 * @param b Second vector
 * @return Sum of the two vectors
 */
vector3_t vec3_add(vector3_t a, vector3_t b) {
  return (vector3_t){a.x + b.x, a.y + b.y, a.z + b.z};
}

/**
 * @brief Updates the linear velocity of the robot
 * Uses trapezoidal integration
 * @param k Struct thats holds the kinematics variables
 * @param xl_linear Linear acceleartion of the robot in world frame
 * @param dt Is related to sampling rate, for example is 0.01f for 100Hz sample
 * rate.
 */
void kin_update(kinematics_t *k, vector3_t xl_linear, float dt) {
  if (dt <= 0.0f)
    return;

  vector3_t dv;
  if (k->flag) {
    // trapezoid: v += 0.5*(a_prev + a_now)*dt
    dv = vec3_scale(vec3_add(k->xl_prev, xl_linear), 0.5 * dt);
  } else {
    // First sample
    dv = vec3_scale(xl_linear, dt);
    k->flag = 1;
  }
  k->v_world = vec3_add(k->v_world, dv);
  k->xl_prev = xl_linear;
}
