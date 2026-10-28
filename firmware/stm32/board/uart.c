#include <string.h>

#include "board.h"
#include "stm32f4xx.h"

/* Powers of two, so the free-running indices wrap into them. */
#define RX_SIZE 1024u
#define TX_SIZE 16384u

/* Receive first: at 921600 baud a byte left unread for 10.8 µs is overwritten. */
#define USART2_PRIORITY 0u
#define TX_DMA_PRIORITY 1u

/* USART2_TX is DMA1 stream 6, channel 4 (RM0383, DMA1 request mapping). */
#define TX_STREAM DMA1_Stream6
#define TX_CHANNEL 4u
#define TX_STREAM_FLAGS (DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6)

static uint8_t rx_ring[RX_SIZE];
/* Written by the receive interrupt. */
static volatile uint32_t rx_head;
static volatile uint32_t rx_tail;
static volatile uint32_t rx_overruns;
static volatile uint32_t rx_dropped;

static uint8_t tx_ring[TX_SIZE];
static volatile uint32_t tx_head;
/* Advanced by the DMA's interrupt, past the bytes it has sent. */
static volatile uint32_t tx_tail;
/* The bytes the DMA has in flight, 0 while it is idle. Changed only with its interrupt masked or in it. */
static volatile uint32_t tx_sending;
static uint32_t tx_dropped_frames;

void board_uart_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    /* PA2 TX and PA3 RX on alternate function 7; RX pulled up, so an idle line reads as one. */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(GPIO_AFRL_AFSEL2 | GPIO_AFRL_AFSEL3)) | (7u << GPIO_AFRL_AFSEL2_Pos) |
                    (7u << GPIO_AFRL_AFSEL3_Pos);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPD3) | GPIO_PUPDR_PUPD3_0;
    GPIOA->MODER = (GPIOA->MODER & ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3)) | GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1;

    /* 16× oversampling: BRR is f / baud in sixteenths, 54 = 3 + 6/16, so 925.9 kBd, +0.47 %. */
    USART2->BRR = (BOARD_APB1_HZ + BOARD_BAUD / 2u) / BOARD_BAUD;
    USART2->CR3 = USART_CR3_DMAT;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    TX_STREAM->CR = 0u;
    while ((TX_STREAM->CR & DMA_SxCR_EN) != 0u) {
    }
    TX_STREAM->PAR = (uint32_t)(uintptr_t)&USART2->DR;

    NVIC_SetPriority(USART2_IRQn, USART2_PRIORITY);
    NVIC_SetPriority(DMA1_Stream6_IRQn, TX_DMA_PRIORITY);
    NVIC_EnableIRQ(USART2_IRQn);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

size_t board_uart_read(uint8_t *out, size_t capacity) {
    uint32_t head = rx_head;
    uint32_t tail = rx_tail;
    size_t n = 0;
    while (tail != head && n < capacity) {
        out[n++] = rx_ring[tail % RX_SIZE];
        tail++;
    }
    rx_tail = tail;
    return n;
}

bool board_uart_received(void) {
    return rx_head != rx_tail;
}

/* With the DMA's interrupt masked, or in it: sends the queued bytes up to the ring's end. */
static void tx_start(void) {
    uint32_t pending = tx_head - tx_tail;
    if (pending == 0u) {
        tx_sending = 0u;
        return;
    }
    uint32_t at = tx_tail % TX_SIZE;
    uint32_t length = pending < TX_SIZE - at ? pending : TX_SIZE - at;
    DMA1->HIFCR = TX_STREAM_FLAGS;
    TX_STREAM->M0AR = (uint32_t)(uintptr_t)&tx_ring[at];
    TX_STREAM->NDTR = length;
    /* The ring's bytes reach SRAM before the DMA reads them. */
    __DSB();
    TX_STREAM->CR = (TX_CHANNEL << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE |
                    DMA_SxCR_EN;
    tx_sending = length;
}

bool board_uart_send(const uint8_t *bytes, size_t length) {
    uint32_t head = tx_head;
    if (length > TX_SIZE - (head - tx_tail)) {
        tx_dropped_frames++;
        return false;
    }
    uint32_t at = head % TX_SIZE;
    size_t first = length < TX_SIZE - at ? length : TX_SIZE - at;
    memcpy(&tx_ring[at], bytes, first);
    memcpy(tx_ring, bytes + first, length - first);
    tx_head = head + (uint32_t)length;

    NVIC_DisableIRQ(DMA1_Stream6_IRQn);
    if (tx_sending == 0u) tx_start();
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    return true;
}

size_t board_uart_room(void) {
    return TX_SIZE - (tx_head - tx_tail);
}

BoardUartCounters board_uart_counters(void) {
    return (BoardUartCounters){.rx_overruns = rx_overruns, .rx_dropped = rx_dropped, .tx_dropped_frames = tx_dropped_frames};
}

void USART2_IRQHandler(void) {
    uint32_t status = USART2->SR;
    if ((status & (USART_SR_RXNE | USART_SR_ORE)) == 0u) return;
    /* Reading DR after SR clears RXNE and the error flags. An overrun keeps the byte before it. */
    uint8_t byte = (uint8_t)USART2->DR;
    if ((status & USART_SR_ORE) != 0u) rx_overruns = rx_overruns + 1u;
    uint32_t head = rx_head;
    if (head - rx_tail == RX_SIZE) {
        rx_dropped = rx_dropped + 1u;
        return;
    }
    rx_ring[head % RX_SIZE] = byte;
    rx_head = head + 1u;
}

void DMA1_Stream6_IRQHandler(void) {
    uint32_t status = DMA1->HISR;
    /* A transfer error disables the stream; its bytes are sent again from the same place. */
    if ((status & DMA_HISR_TEIF6) != 0u) {
        DMA1->HIFCR = DMA_HIFCR_CTEIF6;
        tx_start();
        return;
    }
    if ((status & DMA_HISR_TCIF6) != 0u) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        tx_tail = tx_tail + tx_sending;
        tx_start();
    }
}
