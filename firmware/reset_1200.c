// Strong definition of TinyUSB's CDC line-coding callback.
//
// Deliberately does NOT include tusb.h: that header declares the callback
// TU_ATTR_WEAK, and the attribute on the declaration makes our definition weak
// too. A separate TU with a plain prototype produces a strong symbol, which
// overrides the SDK/TinyUSB weak stub at link time.
//
// The callback only sets a flag: reset_usb_boot() is called from the main loop,
// not from the TinyUSB/USB interrupt context.

typedef struct {
    unsigned int bit_rate;
    unsigned char char_format;
    unsigned char parity_type;
    unsigned char data_bits;
} cdc_line_coding_compat_t;

volatile int bootsel_requested = 0;

void tud_cdc_line_coding_cb(unsigned char itf,
                            cdc_line_coding_compat_t const *p_line_coding) {
    (void)itf;
    if (p_line_coding->bit_rate == 1200) {
        bootsel_requested = 1;
    }
}
