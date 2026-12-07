/*
 * ZIMANI UART MONITOR v1 -- NUCLEO-F429ZI / STM32F429ZI
 * Passive capture only: no motor commands, no simulated feedback.
 * CubeIDE: STM32F429ZI HAL project. Replace Core/Src/main.c with this file.
 * Requires stm32f4xx_hal and startup vector table from CubeIDE.
 */
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>

UART_HandleTypeDef huart1; /* PA10: first observed UART RX */
UART_HandleTypeDef huart2; /* PD6: second observed UART RX */
UART_HandleTypeDef huart3; /* PD8 -> ST-LINK virtual COM port */

#define QUEUE_SIZE 128u /* power of two */
typedef struct {
    uint32_t tick;
    uint8_t port;
    uint8_t bytes[7];
} Frame;
static volatile Frame queue[QUEUE_SIZE];
static volatile uint16_t q_head = 0, q_tail = 0;
static volatile uint32_t queue_drops = 0;
static volatile uint32_t uart_errors[2] = {0, 0};
static volatile uint32_t bad_checksums[2] = {0, 0};
static uint8_t rx_byte[2];
static uint8_t frame_buffer[2][7];
static uint8_t frame_count[2];

static void fail(void) {
    __disable_irq();
    while (1) {}
}

static void uart_init(UART_HandleTypeDef *h, USART_TypeDef *instance,
                      uint32_t baud, uint32_t mode) {
    h->Instance = instance;
    h->Init.BaudRate = baud;
    h->Init.WordLength = UART_WORDLENGTH_8B;
    h->Init.StopBits = UART_STOPBITS_1; /* verify 8N1 vs 8N2 */
    h->Init.Parity = UART_PARITY_NONE;
    h->Init.Mode = mode;
    h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    h->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(h) != HAL_OK) fail();
}

void HAL_UART_MspInit(UART_HandleTypeDef *h) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    if (h->Instance == USART1) {
        __HAL_RCC_USART1_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_10; gpio.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &gpio);
        HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    } else if (h->Instance == USART2) {
        __HAL_RCC_USART2_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_6; gpio.Alternate = GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOD, &gpio);
        HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(USART2_IRQn);
    } else if (h->Instance == USART3) {
        __HAL_RCC_USART3_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
        gpio.Alternate = GPIO_AF7_USART3;
        HAL_GPIO_Init(GPIOD, &gpio);
    }
}

static void process_byte(uint8_t port, uint8_t b) {
    uint8_t n = frame_count[port];
    if (n == 0 && b != 0xA5) return;
    frame_buffer[port][n++] = b;
    if (n < 7) { frame_count[port] = n; return; }
    frame_count[port] = 0;
    uint8_t checksum = 0;
    for (unsigned i = 0; i < 5; ++i) checksum += frame_buffer[port][i];
    if (frame_buffer[port][6] != 0xBB || frame_buffer[port][5] != checksum) {
        bad_checksums[port]++;
        /* Resync if an embedded start marker appears. */
        for (unsigned i = 1; i < 7; ++i) {
            if (frame_buffer[port][i] == 0xA5) {
                unsigned remaining = 7 - i;
                memmove(frame_buffer[port], &frame_buffer[port][i], remaining);
                frame_count[port] = (uint8_t)remaining;
                break;
            }
        }
        return;
    }
    uint16_t next = (q_head + 1u) & (QUEUE_SIZE - 1u);
    if (next == q_tail) { queue_drops++; return; }
    volatile Frame *slot = &queue[q_head];
    slot->tick = HAL_GetTick();
    slot->port = port;
    for (unsigned i = 0; i < 7; ++i) slot->bytes[i] = frame_buffer[port][i];
    q_head = next;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
    if (h->Instance == USART1) {
        process_byte(0, rx_byte[0]);
        HAL_UART_Receive_IT(&huart1, &rx_byte[0], 1);
    } else if (h->Instance == USART2) {
        process_byte(1, rx_byte[1]);
        HAL_UART_Receive_IT(&huart2, &rx_byte[1], 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
    if (h->Instance == USART1) {
        uart_errors[0]++;
        HAL_UART_Receive_IT(&huart1, &rx_byte[0], 1);
    } else if (h->Instance == USART2) {
        uart_errors[1]++;
        HAL_UART_Receive_IT(&huart2, &rx_byte[1], 1);
    }
}
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
void USART3_IRQHandler(void) { HAL_UART_IRQHandler(&huart3); }

static void pc_print(const char *s) {
    HAL_UART_Transmit(&huart3, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

int main(void) {
    HAL_Init();
    /* Keep reset-default HSI clock (16 MHz); no PLL configuration required. */
    uart_init(&huart1, USART1, 9600, UART_MODE_RX);
    uart_init(&huart2, USART2, 9600, UART_MODE_RX);
    uart_init(&huart3, USART3, 115200, UART_MODE_TX_RX);
    HAL_UART_Receive_IT(&huart1, &rx_byte[0], 1);
    HAL_UART_Receive_IT(&huart2, &rx_byte[1], 1);
    pc_print("# ZIMANI_UART_MONITOR_v1 passive; UART 9600 8N1; VCP 115200\r\n");
    uint32_t last_stats = HAL_GetTick();
    for (;;) {
        Frame f;
        uint8_t have = 0;
        __disable_irq();
        if (q_tail != q_head) {
            volatile Frame *src = &queue[q_tail];
            f.tick = src->tick;
            f.port = src->port;
            for (unsigned i = 0; i < 7; ++i) f.bytes[i] = src->bytes[i];
            q_tail = (q_tail + 1u) & (QUEUE_SIZE - 1u);
            have = 1;
        }
        __enable_irq();
        if (have) {
            char line[100];
            snprintf(line, sizeof(line),
                "F,%lu,%c,%02X%02X%02X%02X%02X%02X%02X\r\n",
                (unsigned long)f.tick, f.port ? 'B' : 'A',
                f.bytes[0], f.bytes[1], f.bytes[2], f.bytes[3],
                f.bytes[4], f.bytes[5], f.bytes[6]);
            pc_print(line);
        }
        if (HAL_GetTick() - last_stats >= 5000u) {
            char line[120];
            uint32_t drop, e0, e1, bad0, bad1;
            __disable_irq();
            drop = queue_drops;
            e0 = uart_errors[0]; e1 = uart_errors[1];
            bad0 = bad_checksums[0]; bad1 = bad_checksums[1];
            __enable_irq();
            snprintf(line, sizeof(line),
                "# stats drops=%lu uart_err_A=%lu uart_err_B=%lu bad_A=%lu bad_B=%lu\r\n",
                (unsigned long)drop, (unsigned long)e0, (unsigned long)e1,
                (unsigned long)bad0, (unsigned long)bad1);
            pc_print(line);
            last_stats = HAL_GetTick();
        }
    }
}
