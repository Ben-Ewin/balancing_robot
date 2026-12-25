/* Serial link to the Pico (see pico_link.h). Modelled on uart.c (USART2, the
 * ST-Link console), but with its own queue, thread and parser, so printf and
 * the console are untouched. Unknown lines are ignored without a reply, so a
 * loopback or a floating line cannot start an echo loop. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_ll_usart.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"   /* xPortGetFreeHeapSize */

#include "pico_link.h"
#include "drive.h"

#define PICO_USART       USART1
#define PICO_BAUD        38400U    /* Pico receives with PIO (8-deep FIFO): slow enough for MicroPython */
#define PICO_LINE_MAX    64

static osMessageQueueId_t _rx_q = NULL;
static osThreadId_t       _thread = NULL;
static const osThreadAttr_t _attr = {
    .name = "picoLink",
    .priority = osPriorityBelowNormal,
    .stack_size = 2048   /* bytes. Was 1024: `status` (snprintf of 14 floats) overflowed it
                            into the RX queue allocated just before -> HardFault in
                            xQueueReceive (2026-12-25, first status over the Pico link) */
};
static volatile uint32_t _rx_errors = 0;

static void pico_write(const char *s)
{
    while (*s)
    {
        uint32_t guard = 100000U;           /* ~1 ms worst case per byte at 115200 */
        while (!LL_USART_IsActiveFlag_TXE(PICO_USART) && --guard) { }
        LL_USART_TransmitData8(PICO_USART, (uint8_t)*s++);
    }
}

static void pico_handle_line(char *line)
{
    char *argv[4];
    int argc = 0;
    for (char *p = line; *p && argc < 4; )     /* split on spaces/tabs, in place */
    {
        while (*p == ' ' || *p == '\t') *p++ = '\0';
        if (!*p) break;
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t') p++;
    }
    if (argc == 0) return;

    if (strcmp(argv[0], "drive") == 0 && argc == 3)
    {
        drive_command(strtof(argv[1], NULL), strtof(argv[2], NULL), DRIVE_SRC_PICO);
        pico_write("ok\n");
    }
    else if (strcmp(argv[0], "stop") == 0)
    {
        drive_stop(DRIVE_SRC_PICO);
        pico_write("ok\n");
    }
    else if (strcmp(argv[0], "status") == 0)
    {
        static char buf[200];               /* static: keep it off the 2 kB stack */
        drive_status(buf, sizeof buf);
        pico_write(buf);
    }
    else if (strcmp(argv[0], "ping") == 0)
    {
        pico_write("pong\n");
    }
    /* anything else: ignored (no reply, see the top of this file) */
}

static void pico_thread(void *arg)
{
    (void)arg;
    char line[PICO_LINE_MAX];
    int n = 0;
    printf("PICO_LINK up on USART1 (PA9 TX, PA10 RX), RTOS heap free %u B\n",
           (unsigned)xPortGetFreeHeapSize());
    for (;;)
    {
        uint8_t c;
        if (osMessageQueueGet(_rx_q, &c, NULL, osWaitForever) != osOK) continue;
        if (c == '\r') continue;
        if (c == '\n')
        {
            line[n] = '\0';
            if (n > 0) pico_handle_line(line);
            n = 0;
        }
        else if (n < PICO_LINE_MAX - 1)
        {
            line[n++] = (char)c;
        }
        else
        {
            n = 0;                          /* overlong line: drop it */
        }
    }
}

void pico_link_init(void)
{
    if (_thread) return;

    /* PA9 = TX, PA10 = RX, AF7. Pull-ups keep the lines idle-high when no Pico is fitted. */
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_9, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_9, LL_GPIO_AF_7);
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_9, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetPinOutputType(GPIOA, LL_GPIO_PIN_9, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_9, LL_GPIO_PULL_UP);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_10, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_10, LL_GPIO_AF_7);
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_10, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_10, LL_GPIO_PULL_UP);

    _rx_q = osMessageQueueNew(128, sizeof(uint8_t), NULL);

    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_USART1);
    LL_USART_SetTransferDirection(PICO_USART, LL_USART_DIRECTION_TX_RX);
    LL_USART_ConfigCharacter(PICO_USART, LL_USART_DATAWIDTH_8B, LL_USART_PARITY_NONE,
                             LL_USART_STOPBITS_1);
    /* USART1 is on APB2 (100 MHz here, main.c: APB2CLKDivider = DIV1) */
    LL_USART_SetBaudRate(PICO_USART, HAL_RCC_GetPCLK2Freq(), LL_USART_OVERSAMPLING_16,
                         PICO_BAUD);
    LL_USART_Enable(PICO_USART);
    LL_USART_ClearFlag_ORE(PICO_USART);

    NVIC_SetPriority(USART1_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 6, 0));
    NVIC_EnableIRQ(USART1_IRQn);
    LL_USART_EnableIT_RXNE(PICO_USART);
    LL_USART_EnableIT_ERROR(PICO_USART);

    _thread = osThreadNew(pico_thread, NULL, &_attr);
}

void USART1_IRQHandler(void)
{
    uint32_t sr = LL_USART_ReadReg(PICO_USART, SR);
    if (sr & (LL_USART_SR_ORE | LL_USART_SR_FE | LL_USART_SR_NE | LL_USART_SR_PE))
    {
        (void)LL_USART_ReceiveData8(PICO_USART);   /* SR then DR read clears the flags */
        _rx_errors++;
        return;
    }
    if (sr & LL_USART_SR_RXNE)
    {
        uint8_t c = LL_USART_ReceiveData8(PICO_USART);
        if (_rx_q) osMessageQueuePut(_rx_q, &c, 0U, 0U);   /* drop if full */
    }
}
