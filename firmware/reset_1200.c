// Strong definition of TinyUSB's CDC line-coding callback.
//
// Deliberately does NOT include tusb.h: that header declares the callback
// TU_ATTR_WEAK, and the attribute on the declaration makes our definition weak
// too. A separate TU with a plain prototype produces a strong symbol, which
// overrides the SDK/TinyUSB weak stub at link time.
#include "hardware/watchdog.h"
#include "pico/bootrom.h"

typedef struct {
    unsigned int bit_rate;
    unsigned char char_format;
    unsigned char parity_type;
    unsigned char data_bits;
} cdc_line_coding_compat_t;

void tud_cdc_line_coding_cb(unsigned char itf,
                            cdc_line_coding_compat_t const *p_line_coding) {
    (void)itf;
    if (p_line_coding->bit_rate == 1200) {
        hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);
        reset_usb_boot(0, 0);
    }
}
