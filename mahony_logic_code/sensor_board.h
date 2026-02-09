#ifndef SENSOR_BOARD_H
#define SENSOR_BOARD_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int dummy;
} sensor_board_t;

// Function declarations (implemented in sensor_board_ffi.c)
void delay_ms(uint32_t ms);
sensor_board_t* sensor_board_init(void);

float xl_get_x(sensor_board_t *s);
float xl_get_y(sensor_board_t *s);
float xl_get_z(sensor_board_t *s);

float gyr_get_x(sensor_board_t *s);
float gyr_get_y(sensor_board_t *s);
float gyr_get_z(sensor_board_t *s);

#endif // SENSOR_BOARD_H
