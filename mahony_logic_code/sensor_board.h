#ifndef SENSOR_BOARD_H
#define SENSOR_BOARD_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int dummy;
} sensor_board_t;

// Mock functions referenced in sensor_fusion.c
static inline void delay_ms(uint32_t ms) { (void)ms; }
static inline float xl_get_x(sensor_board_t *s) { (void)s; return 0.0f; }
static inline float xl_get_y(sensor_board_t *s) { (void)s; return 0.0f; }
static inline float xl_get_z(sensor_board_t *s) { (void)s; return 0.0f; }
static inline float gyr_get_x(sensor_board_t *s) { (void)s; return 0.0f; }
static inline float gyr_get_y(sensor_board_t *s) { (void)s; return 0.0f; }
static inline float gyr_get_z(sensor_board_t *s) { (void)s; return 0.0f; }

#endif // SENSOR_BOARD_H
