/* Per-boot identity generated from the on-chip RNG. */
#ifndef BOARD_IDENTITY_H
#define BOARD_IDENTITY_H

#include <stdbool.h>
#include <stdint.h>

uint64_t board_boot_id(void);
uint32_t board_reset_flags(void);
void board_hardware_uid(uint32_t words[3]);
/* Returns the factory record only when the board flash protection is set. */
const uint8_t *board_factory_credential_record(void);

/* RTC backup registers 16–23. Word zero is the commit marker. */
enum { BOARD_FAULT_RECORD_WORDS = 8 };
void board_fault_record_read(uint32_t words[BOARD_FAULT_RECORD_WORDS]);
bool board_fault_record_write(const uint32_t words[BOARD_FAULT_RECORD_WORDS]);

#endif /* BOARD_IDENTITY_H */
