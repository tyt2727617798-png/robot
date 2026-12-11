#ifndef K230_PARSER_H_
#define K230_PARSER_H_

#include "app_config.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * K230 direct target coordinates
 *
 * K230 sends one line per measurement:
 *   <x>,<y>,<z>\n
 *
 * Coordinates are in mm relative to the robot arm base origin.
 *   x: +right / -left
 *   y: +forward
 *   z: height
 *
 * Example:
 *   -34.0,706.3,-0.8
 *===========================================================================*/

typedef struct {
    float x;                 /* mm, +right / -left */
    float y;                 /* mm, +forward */
    float z;                 /* mm, height */
    uint32_t update_count;   /* number of valid updates received */
} k230_target_t;

/* Initialize K230 UART (SCI2) */
void k230_init(void);

/* Copy the latest target; returns false before the first valid line */
bool k230_get_target(k230_target_t *target);

/* Returns true after at least one valid coordinate line was received */
bool k230_has_target(void);

/* UART RX interrupt callback (registered in SCI2 configuration) */
void k230_uart_callback(uart_callback_args_t *p_args);

#endif /* K230_PARSER_H_ */
