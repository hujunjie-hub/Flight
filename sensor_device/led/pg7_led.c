#include "pg7_led.h"
#include "main.h"
#include <stdbool.h>

static Pg7LedPattern current_pattern;
static uint64_t pattern_started_us;
static bool output_lit;

void pg7_led_init(void)
{
    GPIO_InitTypeDef gpio = {
        .Pin = LED_Pin,
        .Mode = GPIO_MODE_OUTPUT_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };

    __HAL_RCC_GPIOG_CLK_ENABLE();
    /* LED2's anode is fed from 3.3 V through R10, and PG7 sinks its current.
     * Preload the inactive high level before enabling the output. */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    HAL_GPIO_Init(LED_GPIO_Port, &gpio);
    current_pattern = PG7_LED_OFF;
    pattern_started_us = 0u;
    output_lit = false;
}

static bool pattern_lit(Pg7LedPattern pattern, uint64_t elapsed_us)
{
    switch (pattern) {
    case PG7_LED_SLOW_FLASH:
        return elapsed_us % 2000000u < 100000u;
    case PG7_LED_DOUBLE_FLASH: {
        const uint32_t phase_us = (uint32_t)(elapsed_us % 1000000u);
        return phase_us < 100000u || (phase_us >= 200000u && phase_us < 300000u);
    }
    case PG7_LED_FAST_FLASH:
        return elapsed_us % 200000u < 100000u;
    default:
        return false;
    }
}

void pg7_led_update(Pg7LedPattern pattern, uint64_t now_us)
{
    if (pattern != current_pattern || now_us < pattern_started_us) {
        current_pattern = pattern;
        pattern_started_us = now_us;
    }

    const bool lit = pattern_lit(pattern, now_us - pattern_started_us);
    if (lit != output_lit) {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, lit ? GPIO_PIN_RESET : GPIO_PIN_SET);
        output_lit = lit;
    }
}
