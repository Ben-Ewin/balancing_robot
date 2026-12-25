#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>

/* Drive layer (2026-12-24): speed + turn-rate commands for the balancing robot.
 * Commands come from either link (ST-Link serial via cmd_parser, or the Pico
 * on USART1 via pico_link); the last command wins. See drive.c. */

enum { DRIVE_SRC_SERIAL = 0, DRIVE_SRC_PICO = 1 };

void  drive_command(float v_mps, float turn_rps, uint8_t src);  /* any thread */
void  drive_stop(uint8_t src);                                  /* any thread */
void  drive_update(uint8_t balancing);       /* every 200 Hz tick, before ctrl_update() */
int   drive_status(char *buf, int n);        /* one-line status, returns length */
uint8_t drive_is_driving(void);             /* 1 while a non-zero command is live */

#endif
