#include "board_identity.h"
#include "board.h"
#include <rtdevice.h>
#include <hw_rng.h>
#include "drv_crypto.h"
#include <stddef.h>

static uint64_t g_boot_id;
static uint32_t g_reset_flags;

uint64_t board_boot_id(void)
{
    return g_boot_id;
}

uint32_t board_reset_flags(void)
{
    return g_reset_flags;
}

const uint8_t *board_factory_credential_record(void)
{
    extern const uint8_t __gcs_credential_start[];
    enum { KEY_SECTOR = 7u };
    const uint32_t rdp = FLASH->OPTSR_CUR & FLASH_OPTSR_RDP;
    if ((rdp != OB_RDP_LEVEL_1 && rdp != OB_RDP_LEVEL_2) ||
        (FLASH->WPSN_CUR1 & (UINT32_C(1) << KEY_SECTOR)))
        return NULL;
    return __gcs_credential_start;
}

static volatile uint32_t *const fault_registers =
    (volatile uint32_t *)(RTC_BASE + offsetof(RTC_TypeDef, BKP16R));

void board_fault_record_read(uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    for (unsigned i = 0; i < BOARD_FAULT_RECORD_WORDS; ++i)
        words[i] = fault_registers[i];
}

bool board_fault_record_write(const uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    const bool was_writable = (PWR->CR1 & PWR_CR1_DBP) != 0u;
    HAL_PWR_EnableBkUpAccess();
    /* Read back the protection state and invalidate the marker before writing
     * any payload. A null payload acknowledges an already journaled record. */
    bool written = (PWR->CR1 & PWR_CR1_DBP) != 0u;
    if (written) {
        fault_registers[0] = 0u;
        written = fault_registers[0] == 0u;
    }
    if (written && words) {
        for (unsigned i = 1; i < BOARD_FAULT_RECORD_WORDS; ++i)
            fault_registers[i] = words[i];
        for (unsigned i = 1; i < BOARD_FAULT_RECORD_WORDS; ++i)
            written = (fault_registers[i] == words[i]) && written;
        if (written) {
            fault_registers[0] = words[0];
            written = fault_registers[0] == words[0];
        }
    }
    if (!was_writable)
        HAL_PWR_DisableBkUpAccess();
    return written;
}

void board_hardware_uid(uint32_t words[3])
{
    words[0] = HAL_GetUIDw0();
    words[1] = HAL_GetUIDw1();
    words[2] = HAL_GetUIDw2();
}

#if defined(BSP_USING_USBD) && defined(RT_USB_DEVICE_CDC)
/* RT-Thread CDC uses the factory UID as the stable USB serial number. */
rt_err_t vcom_get_stored_serno(char *serial, int size)
{
    static const char hex[] = "0123456789ABCDEF";
    uint32_t uid[3];
    if (size < 24)
        return -RT_EINVAL;
    board_hardware_uid(uid);
    for (unsigned word = 0; word < 3; ++word)
        for (unsigned digit = 0; digit < 8; ++digit)
            serial[8u * word + digit] = hex[(uid[word] >> (28u - 4u * digit)) & 0xfu];
    return RT_EOK;
}
#endif

static int board_identity_init(void)
{
    g_reset_flags = RCC->RSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
#ifdef FLIGHT_NOR_LOG_ENABLE
    /* APB interface only. Leave the RTC clock source and backup domain intact. */
    __HAL_RCC_RTC_CLK_ENABLE();
#endif
    rt_uint32_t words[2];
    struct rt_hwcrypto_ctx *rng = rt_hwcrypto_rng_create(rt_hwcrypto_dev_default());
    if (rng == RT_NULL)
    {
        return -RT_ERROR;
    }

    rt_err_t result = stm32_hwcrypto_rng_read(rng, &words[0]);
    if (result == RT_EOK)
    {
        result = stm32_hwcrypto_rng_read(rng, &words[1]);
    }
    rt_hwcrypto_rng_destroy(rng);
    if (result != RT_EOK)
    {
        return result;
    }
    g_boot_id = ((uint64_t)words[0] << 32) | words[1];
    return g_boot_id ? RT_EOK : -RT_ERROR;
}
INIT_COMPONENT_EXPORT(board_identity_init);
