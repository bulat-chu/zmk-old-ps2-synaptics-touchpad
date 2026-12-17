#define PTP_HOST_TEST 1
#define CONFIG_ZMK_LOG_LEVEL 4
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN 1054
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX 5939
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN 394
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX 5591
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_WIDTH_MM10 589
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_HEIGHT_MM10 251
#include "../src/touchpad_ptp.c"
#include <stdio.h>
int main(int argc, char **argv) {
    unsigned n; const uint8_t *d = zmk_touchpad_ptp_descriptor(&n);
    if (argc > 1) { for (unsigned i = 0; i < n; i++) printf("%02x", d[i]); printf("\n"); return 0; }
    uint8_t b[300]; int l;
    printf("descriptor %u bytes\n", n);
    l = zmk_touchpad_ptp_get_feature(REPORT_ID_MAX_COUNT, b); printf("max-count feature (%d): %02x %02x\n", l, b[0], b[1]);
    l = zmk_touchpad_ptp_get_feature(REPORT_ID_PTPHQA, b); printf("ptphqa feature length %d, id %02x, first bytes %02x %02x, last %02x\n", l, b[0], b[1], b[2], b[l-1]);
    printf("mode initially %d; ", zmk_touchpad_ptp_active());
    uint8_t set[2] = {REPORT_ID_INPUT_MODE, 3}; zmk_touchpad_ptp_set_feature(set, 2); printf("after SET input mode 3: %d; ", zmk_touchpad_ptp_active());
    set[1] = 7; zmk_touchpad_ptp_set_feature(set, 2); printf("after SET 7: %d (non-PTP values mean mouse)\n", zmk_touchpad_ptp_active());
    struct zmk_touchpad_ptp_frame f = {.scan_time = 0x1234, .count = 2, .buttons = 0x02};
    f.contact[0] = (struct zmk_touchpad_ptp_contact){.confidence = true, .tip = true, .id = 0, .x = 1000, .y = 2000};
    f.contact[1] = (struct zmk_touchpad_ptp_contact){.confidence = true, .tip = false, .id = 1, .x = 4000, .y = 100};
    size_t k = zmk_touchpad_ptp_pack(&f, b); printf("frame (%zu bytes):", k); for (size_t i = 0; i < k; i++) printf(" %02x", b[i]); printf("\n");
    return 0;
}
