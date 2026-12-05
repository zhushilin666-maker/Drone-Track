#ifndef BOOT_DIAG_H
#define BOOT_DIAG_H
#include <stdint.h>

/* Diagnostic build: HSI -> PLL -> 168MHz, independent of fitted HSE crystal.
 * Change to 0 only after confirming an 8MHz HSE is installed and working. */
#define BOARD_DIAG_USE_HSI 1
extern volatile uint32_t boot_stage;
void boot_diag_write(const char *text);
void boot_diag_panic(const char *reason);
void board_diag_status(void);
int board_diag_led(const char *mode);
#endif
