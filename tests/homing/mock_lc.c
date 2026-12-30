#include "lc.h"
static uint8_t mock_flash[8192];
#undef LC_REF_ADDR
#define LC_REF_ADDR ((uintptr_t)mock_flash)
#include "lc.c"

/* Exercise the real between-pass return without running the optical scan. */
uint8_t test_lc_return_zero(void) { return lc_return_zero(); }
