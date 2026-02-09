#include "sensor_board.h"
#include <stdlib.h>

// Global variables to hold simulation data
static float sim_accel_x = 0.0f;
static float sim_accel_y = 0.0f;
static float sim_accel_z = 0.0f;
static float sim_gyro_x = 0.0f;
static float sim_gyro_y = 0.0f;
static float sim_gyro_z = 0.0f;

static sensor_board_t global_board;

// FFI Setters for Python to push simulation data into C
void set_sim_accel(float x, float y, float z) {
    sim_accel_x = x;
    sim_accel_y = y;
    sim_accel_z = z;
}

void set_sim_gyro(float x, float y, float z) {
    sim_gyro_x = x;
    sim_gyro_y = y;
    sim_gyro_z = z;
}

// Implementations of the hardware functions called by sensor_fusion.c
sensor_board_t* sensor_board_init(void) {
    return &global_board;
}

void delay_ms(uint32_t ms) {
    // Optional: could implement a sleep here, but usually simulation handles timing
}

float xl_get_x(sensor_board_t *s) { (void)s; return sim_accel_x; }
float xl_get_y(sensor_board_t *s) { (void)s; return sim_accel_y; }
float xl_get_z(sensor_board_t *s) { (void)s; return sim_accel_z; }

float gyr_get_x(sensor_board_t *s) { (void)s; return sim_gyro_x; }
float gyr_get_y(sensor_board_t *s) { (void)s; return sim_gyro_y; }
float gyr_get_z(sensor_board_t *s) { (void)s; return sim_gyro_z; }
