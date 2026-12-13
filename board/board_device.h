/* Flight H723 resource overrides. Authority: spec/07 and Flight.ioc. */
#ifndef BOARD_DEVICE_H
#define BOARD_DEVICE_H

/* UM982 is fitted to this Flight product. Loss of reception is a runtime
 * fault/quality state; it must never remove UART4 DMA or PPS capture. */
#if defined(BSP_USING_FLIGHT_DRIVERS) && (!defined(BSP_USING_UART4) || !defined(BSP_UART4_RX_USING_DMA))
#error "Flight requires UM982 UART4 RX DMA and TIM2 CH3 PPS support"
#endif

#define IMU_SPI_BUS_NAME "spi1"
#define IMU_CHIP_SELECT_PIN GET_PIN(C, 4)
#define IMU_RESET_PIN GET_PIN(C, 5)
#define IMU_CHIP_SELECT_PORT GPIOC
#define IMU_CHIP_SELECT_MASK GPIO_PIN_4
#define MAG_I2C_BUS_NAME "hwi2c1"
#define MAG_DATA_READY_PIN GET_PIN(B, 5)
#define BAROMETER_I2C_BUS_NAME "hwi2c4"
#define BAROMETER_DATA_READY_PIN GET_PIN(E, 1)
#define CURRENT_MONITOR_I2C_BUS_NAME "hwi2c2"
#define GNSS_UART_NAME "uart4"
#define GNSS_POWER_PIN GET_PIN(C, 1)
#define GNSS_STATUS_PIN GET_PIN(C, 0)
#define TELEMETRY_UART_NAME "uart2"
#define FLIGHT_UART_CTRL_ABORT_TX 0x101
#define RC_UART_NAME "uart3"
#define PG7_LED_PIN GET_PIN(G, 7)

#define SPI_IRQ_PRIORITY 4u
#define I2C_IRQ_PRIORITY(instance) (((instance) == I2C2) ? 9u : 7u)
#define UART_IRQ_PRIORITY(instance) \
    (((instance) == USART3) ? 5u : (((instance) == UART4) ? 6u : (((instance) == USART2) ? 8u : 12u)))

#define DMA_BUFFER __attribute__((section(".device_dma"), aligned(32)))

#define SPI1_DMA_RX_IRQHandler DMA1_Stream0_IRQHandler
#define SPI1_RX_DMA_INSTANCE DMA1_Stream0
#define SPI1_RX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define SPI1_RX_DMA_IRQ DMA1_Stream0_IRQn
#define SPI1_RX_DMA_PRIORITY DMA_PRIORITY_VERY_HIGH
#define SPI1_RX_DMA_PREEMPT_PRIORITY 4
#define SPI1_DMA_TX_IRQHandler DMA1_Stream1_IRQHandler
#define SPI1_TX_DMA_INSTANCE DMA1_Stream1
#define SPI1_TX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define SPI1_TX_DMA_IRQ DMA1_Stream1_IRQn
#define SPI1_TX_DMA_PRIORITY DMA_PRIORITY_HIGH
#define SPI1_TX_DMA_PREEMPT_PRIORITY 4
#define SPI1_RX_DMA_CONFIG STM32_DMA_CONFIG_INIT_EX(DMA1_Stream0, RCC_AHB1ENR_DMA1EN, \
    DMA1_Stream0_IRQn, 0u, DMA_REQUEST_SPI1_RX, DMA_PRIORITY_VERY_HIGH, 4, 0, \
    DMA_PERIPH_TO_MEMORY, DMA_PINC_DISABLE, DMA_MINC_ENABLE, DMA_PDATAALIGN_HALFWORD, DMA_MDATAALIGN_HALFWORD, DMA_NORMAL)
#define SPI1_TX_DMA_CONFIG STM32_DMA_CONFIG_INIT_EX(DMA1_Stream1, RCC_AHB1ENR_DMA1EN, \
    DMA1_Stream1_IRQn, 0u, DMA_REQUEST_SPI1_TX, DMA_PRIORITY_HIGH, 4, 0, \
    DMA_MEMORY_TO_PERIPH, DMA_PINC_DISABLE, DMA_MINC_ENABLE, DMA_PDATAALIGN_HALFWORD, DMA_MDATAALIGN_HALFWORD, DMA_NORMAL)

#define UART4_DMA_RX_IRQHandler DMA1_Stream2_IRQHandler
#define UART4_RX_DMA_INSTANCE DMA1_Stream2
#define UART4_RX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART4_RX_DMA_IRQ DMA1_Stream2_IRQn
#define UART4_RX_DMA_REQUEST DMA_REQUEST_UART4_RX
#define UART4_RX_DMA_PRIORITY DMA_PRIORITY_HIGH
#define UART4_RX_DMA_PREEMPT_PRIORITY 6
#define UART1_DMA_RX_IRQHandler DMA1_Stream3_IRQHandler
#define UART1_RX_DMA_INSTANCE DMA1_Stream3
#define UART1_RX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART1_RX_DMA_IRQ DMA1_Stream3_IRQn
#define UART1_RX_DMA_REQUEST DMA_REQUEST_USART1_RX
#define UART1_RX_DMA_PREEMPT_PRIORITY 12
#define UART1_DMA_TX_IRQHandler DMA1_Stream4_IRQHandler
#define UART1_TX_DMA_INSTANCE DMA1_Stream4
#define UART1_TX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART1_TX_DMA_IRQ DMA1_Stream4_IRQn
#define UART1_TX_DMA_REQUEST DMA_REQUEST_USART1_TX
#define UART1_TX_DMA_PREEMPT_PRIORITY 12
#define UART2_DMA_RX_IRQHandler DMA1_Stream5_IRQHandler
#define UART2_RX_DMA_INSTANCE DMA1_Stream5
#define UART2_RX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART2_RX_DMA_IRQ DMA1_Stream5_IRQn
#define UART2_RX_DMA_REQUEST DMA_REQUEST_USART2_RX
#define UART2_RX_DMA_PREEMPT_PRIORITY 8
#define UART3_DMA_RX_IRQHandler DMA1_Stream6_IRQHandler
#define UART3_RX_DMA_INSTANCE DMA1_Stream6
#define UART3_RX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART3_RX_DMA_IRQ DMA1_Stream6_IRQn
#define UART3_RX_DMA_REQUEST DMA_REQUEST_USART3_RX
#define UART3_RX_DMA_PRIORITY DMA_PRIORITY_HIGH
#define UART3_RX_DMA_PREEMPT_PRIORITY 5
#define UART2_DMA_TX_IRQHandler DMA1_Stream7_IRQHandler
#define UART2_TX_DMA_INSTANCE DMA1_Stream7
#define UART2_TX_DMA_RCC RCC_AHB1ENR_DMA1EN
#define UART2_TX_DMA_IRQ DMA1_Stream7_IRQn
#define UART2_TX_DMA_REQUEST DMA_REQUEST_USART2_TX
#define UART2_TX_DMA_PREEMPT_PRIORITY 8

#define I2C2_DMA_RX_IRQHandler DMA2_Stream0_IRQHandler
#define I2C2_RX_DMA_INSTANCE DMA2_Stream0
#define I2C2_RX_DMA_RCC RCC_AHB1ENR_DMA2EN
#define I2C2_RX_DMA_IRQ DMA2_Stream0_IRQn
#define I2C2_RX_DMA_PRIORITY DMA_PRIORITY_MEDIUM
#define I2C2_RX_DMA_PREEMPT_PRIORITY 9
#define I2C2_DMA_TX_IRQHandler DMA2_Stream1_IRQHandler
#define I2C2_TX_DMA_INSTANCE DMA2_Stream1
#define I2C2_TX_DMA_RCC RCC_AHB1ENR_DMA2EN
#define I2C2_TX_DMA_IRQ DMA2_Stream1_IRQn
#define I2C2_TX_DMA_PRIORITY DMA_PRIORITY_MEDIUM
#define I2C2_TX_DMA_PREEMPT_PRIORITY 9

#define I2C1_BUS_CONFIG { .Instance=I2C1, .name="hwi2c1", .timing=0x20A7313Bu, \
    .timeout=10, .evirq_type=I2C1_EV_IRQn, .erirq_type=I2C1_ER_IRQn }
#define I2C2_BUS_CONFIG { .Instance=I2C2, .name="hwi2c2", .timing=0x20A7313Bu, \
    .timeout=10, .evirq_type=I2C2_EV_IRQn, .erirq_type=I2C2_ER_IRQn }
/* BMP585 requires an 8 ms DRDY association window and a bounded retry. The
 * transfer bound is 2 ms on purpose: a delayed/false completion is aborted
 * quickly and the same latched conversion is re-read, which is faster than
 * waiting out a scheduler/SWD stall. The recovery path must not log
 * synchronously on this hot failure path (H723 2026-11-29: console ULOG output
 * turned each abort into 18-61 ms, past the association window). */
#define I2C4_BUS_CONFIG { .Instance=I2C4, .name="hwi2c4", .timing=0x20A7313Bu, \
    .timeout=5, .evirq_type=I2C4_EV_IRQn, .erirq_type=I2C4_ER_IRQn }

#endif
