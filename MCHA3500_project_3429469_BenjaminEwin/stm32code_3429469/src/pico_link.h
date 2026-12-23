#ifndef PICO_LINK_H
#define PICO_LINK_H

/* Serial link to the Raspberry Pi Pico W (2026-12-24): USART1, 38400 8N1.
 *   STM32 PA9  (USART1_TX, Nucleo CN10-21) -> Pico GP10 (PCB net GPIO10)
 *   STM32 PA10 (USART1_RX, Nucleo CN10-33) <- Pico GP11 (PCB net GPIO11)
 * Same text commands as the drive layer (drive.c): drive / stop / status,
 * plus "ping" -> "pong". Replies go back on the same link. */
void pico_link_init(void);

#endif
