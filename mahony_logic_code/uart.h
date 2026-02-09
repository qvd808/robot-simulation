#ifndef UART_H
#define UART_H

#include <stdio.h>

typedef enum {
    UART0,
    UART1
} uart_id_t;

static inline void uart_transmit_string(uart_id_t id, const char *str) {
    (void)id;
    printf("UART: %s", str);
}

#endif // UART_H
