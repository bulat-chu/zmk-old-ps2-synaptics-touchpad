#define TPAD_HOST_TEST 1
#define CONFIG_ZMK_LOG_LEVEL 4
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Z_ON 30
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SPEED_PERCENT 25
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TAP_MAX_MS 310
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TAP_MOVE 150
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_DRAG_WINDOW_MS 300
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TYPING_GUARD_MS 350
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PALM_PACKETS 4
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP 1
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_RECOVERY 1
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SLEEP_WHEN_OFF 1
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_RECOVERY_STALL_MS 300
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_THIRD_FINGER_ON_PACKETS 6
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_THIRD_FINGER_OFF_PACKETS 3
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_MATCH_MAX 1500
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_THIRD_FINGER 1
#ifndef AGMFRAMES
#define AGMFRAMES 1
#endif
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_FRAME_ON_AGM AGMFRAMES
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_LIFT_GRACE_FRAMES 3
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_F2_STALE_MS 100
#ifndef NATURAL
#define NATURAL 1
#endif
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_NATURAL_SCROLL NATURAL
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SCROLL_MM_PER_NOTCH_X10 40
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SCROLL_AXIS_LOCK 1
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SUPPRESS_DOWN_PACKETS 3
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SUPPRESS_COUNT_CHANGE_PACKETS 3
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_HOOKBACK_Z 80
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LAND_Z_RISE 6
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LAND_MAX_PACKETS 15
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LIFT_DELAY_PACKETS 3
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_MAX_JUMP 800
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Z_OFF 25
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN 1054
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX 5939
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN 394
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX 5591
#define CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LOG_INTERVAL_MS 500
#include "../src/input_touchpad_synaptics_ps2.c"
#include <stdlib.h>

static bool ptp_on;
void zmk_touchpad_ptp_get_stats(uint32_t *a, uint32_t *b, uint32_t *c, uint32_t *e, uint32_t *f) { *a = *b = *c = *e = *f = 0; }
bool zmk_touchpad_ptp_active(void) { return ptp_on; }
static struct zmk_touchpad_ptp_frame frames[4000]; static int nframes;
int zmk_touchpad_ptp_send(const struct zmk_touchpad_ptp_frame *f) { if (nframes < 4000) frames[nframes++] = *f; return 0; }
static void show_frames(int from) {
    for (int i = from; i < nframes; i++) { const struct zmk_touchpad_ptp_frame *f = &frames[i];
        printf("   frame t=%5u count=%d btn=%d%d%d |", f->scan_time, f->count, f->buttons&1, (f->buttons>>1)&1, (f->buttons>>2)&1);
        for (int c = 0; c < f->count; c++) printf(" [id%d %s%s x=%4u y=%4u]", f->contact[c].id, f->contact[c].tip ? "DOWN" : "up  ", f->contact[c].confidence ? "" : " PALM", f->contact[c].x, f->contact[c].y);
        printf("\n"); }
}
void k_work_init_delayable(struct k_work_delayable *w, void (*hd)(struct k_work *)) { w->work.handler = hd; }
struct k_work_delayable *k_work_delayable_from_work(struct k_work *w) { return (struct k_work_delayable *)w; }
int k_work_reschedule(struct k_work_delayable *w, int delay) { w->work.handler(&w->work); return 0; } /* the delay passes at once */
int k_work_cancel_delayable(struct k_work_delayable *w) { return 0; }
static uint32_t fake_ms;
static long ev_x, ev_y, ev_w, ev_hw; static int ev_n;
int input_report_rel(const struct device *dev, uint16_t code, int32_t v, bool sync, int to) { if (code == INPUT_REL_X) ev_x += v; else if (code == INPUT_REL_Y) ev_y += v; else if (code == INPUT_REL_WHEEL) ev_w += v; else ev_hw += v; ev_n++; return 0; }
static int btn_left_down, btn_left_presses;
int input_report_key(const struct device *dev, uint16_t code, int32_t v, bool sync, int to) { if (code == INPUT_BTN_0) { btn_left_down = v; btn_left_presses += v; } printf("   [EVENT key %s %s]\n", code==INPUT_BTN_0?"BTN_LEFT":code==INPUT_BTN_1?"BTN_RIGHT":"BTN_MIDDLE", v?"press":"release"); return 0; }
uint32_t k_uptime_get_32(void) { return fake_ms; }
int k_msleep(int x) { return 0; }
int k_sleep(int x) { return 0; }
int k_sem_take(struct k_sem *s, int t) { if (s->c > 0) { s->c--; return 0; } return -EAGAIN; }
void k_sem_give(struct k_sem *s) { if (s->c < 1) s->c++; }
void k_sem_reset(struct k_sem *s) { s->c = 0; }
void k_msgq_init(struct k_msgq *q, char *buf, size_t sz, int cap) { q->buf=(uint8_t*)buf; q->sz=sz; q->cap=cap; q->head=q->cnt=0; }
int k_msgq_put(struct k_msgq *q, const void *d, int to) { if (q->cnt==q->cap) return -ENOMSG; memcpy(q->buf + ((q->head+q->cnt)%q->cap)*q->sz, d, q->sz); q->cnt++; return 0; }
int k_msgq_get(struct k_msgq *q, void *d, int to) { if (!q->cnt) return -ENOMSG; memcpy(d, q->buf + q->head*q->sz, q->sz); q->head=(q->head+1)%q->cap; q->cnt--; return 0; }
int k_thread_create(struct k_thread *t, uint8_t *s, size_t z, k_thread_entry_t e, void *a, void *b, void *c, int p, int o, int d) { return 0; }
int gpio_pin_configure_dt(const struct gpio_dt_spec *s, gpio_flags_t f) { return 0; }
int gpio_pin_set_dt(const struct gpio_dt_spec *s, int v) { return 0; }

/* ---- fake Synaptics pad (replaces the bit-banged transport) ---- */
static uint8_t rxq[64]; static int rxn, rxh;
static void push(uint8_t b) { rxq[(rxh + rxn++) % 64] = b; }
static int st_nres, st_wait_param; static uint8_t st_arg; static uint8_t last_cmd;
static uint8_t last_mode = 0xff, last_agm_arg = 0xff; static char seq[256]; static int seq_n;
static int reporting, f5_count; static int fail_first_e6 = 1;
int tp_read(const struct tpad_data *d, uint8_t *out, uint32_t timeout_ms) { if (!rxn) return -ETIMEDOUT; *out = rxq[rxh]; rxh = (rxh + 1) % 64; rxn--; return 0; }
static void answer(uint8_t q) {
    static const uint8_t ident[3] = {0x04,0x47,0x17}, model[3]={0x01,0xe0,0xb1}, caps[3]={0xd0,0x47,0xb1},
        ex0c[3]={0x0a,0x00,0x00}, res[3]={0x53,0x80,0xcf}, zero[3]={0,0,0};
    const uint8_t *r = zero;
    switch (q) { case 0: r = ident; break; case 3: r = model; break; case 2: r = caps; break; case 0x0c: r = ex0c; break; case 8: r = res; break; }
    for (int i = 0; i < 3; i++) push(r[i]);
}
int tp_write(const struct tpad_data *d, uint8_t v) {
    if (fail_first_e6 && v == 0xE6) { fail_first_e6 = 0; return -ETIMEDOUT; }
    push(0xFA);
    if (st_wait_param) {
        st_wait_param = 0;
        if (last_cmd == 0xF3) {
            seq_n += snprintf(seq + seq_n, sizeof seq - seq_n, "F3 %02X (after sliced %02X); ", v, st_arg);
            if (v == 0x14) last_mode = st_arg;
            if (v == 0xC8) last_agm_arg = st_arg;
        } else { st_arg = (st_arg << 2) | (v & 3); st_nres++; }
        return 0;
    }
    last_cmd = v;
    switch (v) {
    case 0xE6: st_nres = 0; st_arg = 0; break;
    case 0xE8: st_wait_param = 1; break;
    case 0xE9: if (st_nres == 4) answer(st_arg); st_nres = 0; break;
    case 0xF3: st_wait_param = 1; break;
    case 0xF5: reporting = 0; f5_count++; seq_n += snprintf(seq + seq_n, sizeof seq - seq_n, "F5; "); break;
    case 0xF4: reporting = 1; seq_n += snprintf(seq + seq_n, sizeof seq - seq_n, "F4; "); break;
    case 0xFF: push(0xAA); push(0x00); break;
    }
    return 0;
}

int main(int argc, char **argv) {
    /* 1) init sequence against the fake pad (the first E6 transfer is lost on purpose) */
    k_msgq_init(&tpad_data.pkt_q, tpad_data.pkt_q_buf, sizeof(struct tpad_pkt), TPAD_PKT_QUEUE_LEN);
    int rc = tpad_init_device(&tpad_data);
    printf("INIT rc=%d mode=0x%02X agm_arg=0x%02X reporting=%d\nSEQ: %s\n", rc, last_mode, last_agm_arg, reporting, seq);

    /* 1b) buttons: synthetic packets (b0 bit0 = left, bit1 = right), no finger on the pad */
    {
        static const uint8_t pk[][6] = {
            {0x80,0,0,0xc0,0,0}, {0x81,0,0,0xc0,0,0}, {0x81,0,0,0xc0,0,0}, {0x83,0,0,0xc0,0,0},
            {0x82,0,0,0xc0,0,0}, {0x80,0,0,0xc0,0,0},
            /* one finger in the middle, left button down */
            {0x81,0x42,0xff,0xc4,0x77,0x77}, {0x80,0x42,0xff,0xc4,0x77,0x77} };
        for (unsigned i = 0; i < sizeof pk / sizeof pk[0]; i++) {
            fake_ms = 1000 + i * 12;
            for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[i][j]);
            struct tpad_pkt pkt;
            while (k_msgq_get(&tpad_data.pkt_q, &pkt, 0) == 0) tpad_handle_packet(&tpad_data, &pkt);
        }
    }

    /* 1c) hysteresis: z walks 28 31 27 24 28 (single finger, w=4): touch starts at 31, stays at 27, ends at 24 */
    {
        static const int zs[] = {0, 28, 31, 27, 24, 28, 0};
        for (unsigned i = 0; i < sizeof zs / sizeof zs[0]; i++) {
            uint8_t pk[6] = {0x80, 0x42, (uint8_t)zs[i], 0xc0, 0x77, 0x77};   /* w=4..7: b0 bit5 */
            pk[0] |= 0x10;                                                   /* single finger (w=4) */
            fake_ms = 5000 + i * 300;
            for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[j]);
            struct tpad_pkt pkt;
            while (k_msgq_get(&tpad_data.pkt_q, &pkt, 0) == 0) { printf("z=%3d -> ", zs[i]); tpad_handle_packet(&tpad_data, &pkt); printf("   touch1=%d\n", tpad_data.touch1); }
        }
    }

    /* 1d) suppression: landing, moves, one glitch jump, lifting */
    {
        struct tp { int x, y, z; const char *what; } seq[] = {
            {1,1,5,"landing noise x=y=1"}, {2000,2000,35,"down 1"}, {2010,2000,40,"down 2"}, {2020,2000,60,"down 3"},
            {2030,2000,90,"move +10"}, {2040,2000,120,"move +10"}, {5040,2000,120,"GLITCH +3000"}, {2050,2000,120,"move +10 (vs 2040)"},
            {2060,2000,120,"move +10"}, {2070,2000,90,"move +10"}, {2080,2000,55,"z=55 not yet lifting"}, {2200,2000,45,"lifting z=45 (hook: ignored)"},
            {2400,2000,35,"lifting z=35 (hook: ignored)"}, {2600,2000,27,"lifting z=27 (hook: ignored)"}, {2800,2000,20,"released"} };
        tpad_data.acc_dx = 0; tpad_data.have_last = false;
        printf("--- suppression test (acc = cursor movement that would be sent)\n");
        for (unsigned i = 0; i < sizeof seq / sizeof seq[0]; i++) {
            uint8_t pk[6] = {0x90, (uint8_t)(((seq[i].y >> 4) & 0xf0) | ((seq[i].x >> 8) & 0x0f)), (uint8_t)seq[i].z,
                             (uint8_t)(0xc0 | (((seq[i].x >> 12) & 1) << 4) | (((seq[i].y >> 12) & 1) << 5)),
                             (uint8_t)(seq[i].x & 0xff), (uint8_t)(seq[i].y & 0xff)};
            fake_ms = 20000 + i * 12;
            for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[j]);
            struct tpad_pkt pkt;
            while (k_msgq_get(&tpad_data.pkt_q, &pkt, 0) == 0) tpad_handle_packet(&tpad_data, &pkt);
            printf("%-34s acc_dx=%4d  sup(down=%u count=%u hook=%u jump=%u)\n", seq[i].what, tpad_data.acc_dx,
                   tpad_data.stat_down, tpad_data.stat_count, tpad_data.stat_hook, tpad_data.stat_jump);
        }
    }

    /* 1e) cursor motion: 1 finger right by 100 units in 10 steps, then up by 100 units in 10 steps */
    {
        int dev_dummy; (void)dev_dummy;
        tpad_data.dev = (const struct device *)&tpad_data;
        for (int pass = 0; pass < 2; pass++) {
            /* lift first so that the state is clean */
            uint8_t up[6] = {0x90, 0, 0, 0xc0, 0, 0};
            for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, up[j]);
            struct tpad_pkt pk0;
            while (k_msgq_get(&tpad_data.pkt_q, &pk0, 0) == 0) tpad_handle_packet(&tpad_data, &pk0);
            ev_x = ev_y = 0; ev_n = 0;
            int x0 = 3000, y0 = 3000;
            for (int i = 0; i < 20; i++) {
                int x = x0 + (pass == 0 && i >= 5 ? (i - 5) * 10 : 0);
                int y = y0 + (pass == 1 && i >= 5 ? (i - 5) * 10 : 0);
                uint8_t pk[6] = {0x90, (uint8_t)(((y >> 4) & 0xf0) | ((x >> 8) & 0x0f)), 120,
                                 (uint8_t)(0xc0 | (((x >> 12) & 1) << 4) | (((y >> 12) & 1) << 5)),
                                 (uint8_t)(x & 0xff), (uint8_t)(y & 0xff)};
                fake_ms = 30000 + pass * 1000 + i * 12;
                for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[j]);
                struct tpad_pkt pkt;
                while (k_msgq_get(&tpad_data.pkt_q, &pkt, 0) == 0) tpad_handle_packet(&tpad_data, &pkt);
            }
            printf("MOTION %s: finger moved 150 units -> cursor REL_X=%ld REL_Y=%ld (%d events; first packets suppressed)\n",
                   pass == 0 ? "right" : "up   ", ev_x, ev_y, ev_n);
        }
    }

    /* 1f) tap / drag / palm / typing scenarios */
    {
        tpad_data.dev = (const struct device *)&tpad_data;
        #define SEND(X,Y,Z,W,MS) do { int _x=(X),_y=(Y),_w=(W); \
            uint8_t _p[6] = {(uint8_t)(0x80 | (((_w>>2)&3)<<4) | (((_w>>1)&1)<<2)), (uint8_t)(((_y>>4)&0xf0)|((_x>>8)&0x0f)), (uint8_t)(Z), \
                (uint8_t)(0xc0 | ((_w&1)<<2) | (((_x>>12)&1)<<4) | (((_y>>12)&1)<<5)), (uint8_t)(_x&0xff), (uint8_t)(_y&0xff)}; \
            fake_ms = (MS); for (int _j=0;_j<6;_j++) tpad_rx_byte(&tpad_data, _p[_j]); struct tpad_pkt _k; \
            while (k_msgq_get(&tpad_data.pkt_q,&_k,0)==0) tpad_handle_packet(&tpad_data,&_k); } while (0)
        /* finger on the pad from t0 for dur ms (single finger, w=4, z=120), moving by (mx,my) per 12 ms */
        #define TOUCH(T0,DUR,X0,Y0,MX,MY,W) do { int _n=(DUR)/12; for (int _i=0;_i<_n;_i++) SEND((X0)+(MX)*_i,(Y0)+(MY)*_i,120,(W),(T0)+_i*12); \
            SEND(0,0,0,4,(T0)+_n*12); SEND(0,0,0,4,(T0)+_n*12+12); } while (0)
        SEND(0,0,0,4,99000); SEND(0,0,0,4,99012); SEND(0,0,0,4,99024);   /* clean state: fingers up */
        printf("--- scenario: quick tap (100 ms, still)\n");            TOUCH(100000, 100, 3000,3000, 0,0, 4);
        printf("--- scenario: long touch (500 ms, still): no click\n"); TOUCH(101000, 500, 3000,3000, 0,0, 4);
        printf("--- scenario: moving finger (200 ms, 20 units/packet): no click\n"); TOUCH(102000, 200, 3000,3000, 20,0, 4);
        printf("--- scenario: tap, then touch again after 150 ms and move (drag)\n");
        TOUCH(103000, 100, 3000,3000, 0,0, 4);
        TOUCH(103000+100+24+150, 300, 3000,3000, 10,0, 4);
        printf("--- scenario: tap, then touch again after 600 ms (just a new touch, no drag)\n");
        TOUCH(105000, 100, 3000,3000, 0,0, 4);
        TOUCH(105000+100+24+600, 100, 3000,3000, 0,0, 4);
        printf("--- scenario: key pressed 100 ms before the touch: ignored\n");
        fake_ms = 108000; atomic_set(&tpad_data.last_key_ms, 108000-100); atomic_set(&tpad_data.have_key, true);
        ev_x = ev_y = 0; TOUCH(108000, 100, 3000,3000, 10,0, 4);
        printf("    cursor motion during ignored touch: (%ld,%ld)\n", ev_x, ev_y);
        printf("--- scenario: key pressed during a tap: no click\n");
        atomic_set(&tpad_data.last_key_ms, 0); atomic_set(&tpad_data.have_key, false);
        { int t0 = 110000; for (int i=0;i<8;i++) { if (i==4) { atomic_set(&tpad_data.last_key_ms, t0 + i*12 - 3); atomic_set(&tpad_data.have_key, true); } SEND(3000,3000,120,4,t0+i*12); } SEND(0,0,0,4,t0+8*12); SEND(0,0,0,4,t0+9*12); }
        atomic_set(&tpad_data.have_key, false);
        printf("--- scenario: palm (w=9 for 300 ms, moving): no click, no motion\n");
        ev_x = ev_y = 0; TOUCH(112000, 300, 3000,3000, 10,0, 9);
        printf("    cursor motion during palm: (%ld,%ld)\n", ev_x, ev_y);
        printf("--- scenario: two fingers tap: no click\n");
        { int t0 = 114000; for (int i=0;i<8;i++) SEND(3000,3000,120,0,t0+i*12); SEND(0,0,0,4,t0+8*12); SEND(0,0,0,4,t0+9*12); }
        printf("--- scenario: light landing (pressure ramp 30..255, position drifting) + hold + lift-off drift\n");
        {   int zr[] = {30,40,52,64,80,100,140,200,255,255,255,255,255,255,255,255,255,255,255,255}; int t0 = 116000; int x = 3000;
            ev_x = ev_y = 0;
            for (int i = 0; i < 20; i++) { int xx = x; if (i < 9) xx = x + i*10; else if (i >= 17) xx = x + 80 + (i-16)*15; else xx = x + 80;
                SEND(xx, 3000, zr[i], 4, t0 + i*12); }
            SEND(0,0,0,4,t0+20*12); SEND(0,0,0,4,t0+21*12);
            printf("    cursor motion: (%ld,%ld)  [the raw drift was +80 while landing and +45 while lifting = 125 units = 31 steps]\n", ev_x, ev_y); }
        printf("--- scenario: same, but the finger really moves 100 units during the hold\n");
        {   int t0 = 118000; int x = 3000; ev_x = ev_y = 0;
            for (int i = 0; i < 24; i++) { int z = i < 8 ? 40 + i*30 : 255; if (z > 255) z = 255; int xx = i < 9 ? x + i*10 : x + 80 + (i-9)*10;
                SEND(xx, 3000, z, 4, t0 + i*12); }
            SEND(0,0,0,4,t0+24*12); SEND(0,0,0,4,t0+25*12);
            printf("    cursor motion: (%ld,%ld)  [finger travelled %d units]\n", ev_x, ev_y, 80 + 14*10 - 80); }
        /* two fingers: slot-1 packet (w=0) and advanced-gesture packet for finger 2, alternating */
        #define AGM(X,Y,Z,MS) do { int _x=(X)>>1,_y=(Y)>>1,_z=(Z)>>1; \
            uint8_t _p[6] = {0x84,(uint8_t)(_x&0xff),(uint8_t)(_y&0xff),(uint8_t)(0xc0|(_z&0x30)),(uint8_t)(((_x>>8)&0x0f)|(((_y>>8)&0x0f)<<4)),(uint8_t)(0x10|(_z&0x0f))}; \
            fake_ms=(MS); for (int _j=0;_j<6;_j++) tpad_rx_byte(&tpad_data, _p[_j]); struct tpad_pkt _k; \
            while (k_msgq_get(&tpad_data.pkt_q,&_k,0)==0) tpad_handle_packet(&tpad_data,&_k); } while (0)
        #define TWO(T0,DUR,XA,YA,XB,YB,MX,MY) do { int _n=(DUR)/24; for (int _i=0;_i<_n;_i++) { \
            SEND((XA)+(MX)*_i,(YA)+(MY)*_i,255,0,(T0)+_i*24); AGM((XB)+(MX)*_i,(YB)+(MY)*_i,126,(T0)+_i*24+12); } } while (0)
        #define UP(T0) do { SEND(0,0,0,4,(T0)); SEND(0,0,0,4,(T0)+12); SEND(0,0,0,4,(T0)+24); } while (0)
        printf("--- scenario: two fingers move up by 30 mm (x res 83: 60 units/packet x 41 packets = 2460 units = 11.9 mm at 207 u/mm: about 3 notches of 4 mm)\n");
        ev_w = ev_hw = ev_x = ev_y = 0; TWO(120000, 1000, 2500,1500, 3800,1500, 0,60); UP(121000);
        printf("    wheel=%ld hwheel=%ld cursor=(%ld,%ld)\n", ev_w, ev_hw, ev_x, ev_y);
        printf("--- scenario: two fingers move right (80 units/packet x 41 = 3280 units = 39.5 mm at 83 u/mm: about 9-10 notches)\n");
        ev_w = ev_hw = ev_x = ev_y = 0; TWO(122000, 1000, 2000,3000, 3300,3000, 80,0); UP(123000);
        printf("    wheel=%ld hwheel=%ld cursor=(%ld,%ld)\n", ev_w, ev_hw, ev_x, ev_y);
        printf("--- scenario: two-finger tap (100 ms, still): right click\n");
        TWO(124000, 96, 2500,3000, 3800,3000, 0,0); UP(124200);
        printf("--- scenario: two fingers scroll 400 ms, then ONE finger stays and keeps moving: no cursor motion\n");
        ev_w = ev_hw = ev_x = ev_y = 0; TWO(125000, 480, 2500,1500, 3800,1500, 0,60);
        TOUCH(125480, 300, 2560+0, 2400, 20, 0, 4); printf("    wheel=%ld cursor=(%ld,%ld)\n", ev_w, ev_x, ev_y);
        /* ================= PTP mode ================= */
        printf("=== PTP mode on\n"); ptp_on = true; SEND(0,0,0,4,130000); SEND(0,0,0,4,130012);   /* mode switch is noticed with the next packet */
        printf("--- PTP: one finger 120 ms (y flip: pad y=5591 is the TOP edge -> 0)\n");
        { int f0 = nframes; ev_x = ev_y = ev_w = 0; int t0 = 131000;
          for (int i = 0; i < 10; i++) SEND(1054 + i*10, 5591 - i*10, 120, 4, t0 + i*12);
          UP(t0 + 120); show_frames(f0);
          printf("   mouse events while in PTP mode: cursor=(%ld,%ld) wheel=%ld  (must be 0)\n", ev_x, ev_y, ev_w); }
        printf("--- PTP: two fingers, then the FIRST one lifts and the second stays (id must stay 1)\n");
        { int f0 = nframes; int t0 = 133000;
          for (int i = 0; i < 3; i++) { SEND(2000,3000,255,0,t0+i*24); AGM(4500,3000,126,t0+i*24+12); }
          for (int i = 3; i < 5; i++) { SEND(4500,3000,255,4,t0+i*24); }            /* the left finger left: the right one is slot 1 now */
          UP(t0 + 5*24); show_frames(f0); }
        printf("--- PTP: three fingers really present (w=1 for 10 packets): the third contact appears after the debounce and follows the middle of the other two\n");
        { int f0 = nframes; int t0 = 135000;
          for (int i = 0; i < 2; i++) { SEND(2000,3000,255,0,t0+i*24); AGM(4000,3000,126,t0+i*24+12); }
          for (int i = 2; i < 12; i++) { SEND(2000,3000,255,1,t0+i*24); AGM(4000,3000,126,t0+i*24+12); }
          for (int i = 12; i < 17; i++) { SEND(2000,3000,255,0,t0+i*24); AGM(4000,3000,126,t0+i*24+12); }
          UP(t0 + 17*24); show_frames(f0); }
        printf("--- PTP: two fingers while the pad's three-finger flag flickers (w = 0,0,1,0,0,0,1,0,1,0,...): must stay two contacts\n");
        { int f0 = nframes; int t0 = 136500; int wf[] = {0,0,1,0,0,0,1,0,1,0,0,0,1,0,0,0,0,1,0,0};
          for (int i = 0; i < 20; i++) { SEND(2000+i*10,3000,255,wf[i],t0+i*24); AGM(4000+i*10,3000,126,t0+i*24+12); }
          UP(t0 + 20*24);
          int three = 0; for (int i = f0; i < nframes; i++) if (frames[i].count == 3) three++;
          printf("   frames with a third contact: %d of %d (must be 0)\n", three, nframes - f0); }
        printf("--- PTP: two fingers scrolling, the second finger's packets are missing for 2 pairs and weak (z=10) for 2 more: contact 1 must NOT lift\n");
        { int f0 = nframes; int t0 = 137500; int lifted1 = 0;
          for (int i = 0; i < 16; i++) { int x = 2000, y = 3000 + i*30;
              SEND(x,y,255,0,t0+i*24);
              if (i != 6 && i != 7) AGM(x+2000,y,(i==9||i==10)?20:126,t0+i*24+12); }
          UP(t0 + 16*24);
          for (int i = f0; i < nframes; i++) if (frames[i].count == 2 && !frames[i].contact[1].tip && i < nframes - 2) lifted1++;
          int two = 0; for (int i = f0; i < nframes; i++) if (frames[i].count == 2 && frames[i].contact[0].tip && frames[i].contact[1].tip) two++;
          printf("   frames with both fingers down: %d, premature lifts of contact 1: %d (must be 0)\n", two, lifted1); }
        printf("--- PTP: SCROLL like in the log: two fingers 1800 units apart, both move up 200 units/packet pair for 0.6 s then down\n");
        { int f0 = nframes; int t0 = 150000;
          for (int i = 0; i < 25; i++) { int y = 1100 + i*130; SEND(4571,y,255,0,t0+i*24); AGM(2802,y,126,t0+i*24+12); }
          for (int i = 25; i < 50; i++) { int y = 1100 + (50-i)*130; SEND(4571,y,255,0,t0+i*24); AGM(2802,y,126,t0+i*24+12); }
          UP(t0+50*24);
          /* summary: how many frames, ids, y range per contact, and any contact that jumps more than 600 units between two frames */
          int ymin[3]={99999,99999,99999}, ymax[3]={0,0,0}, jumps=0, last[3]={-1,-1,-1}, cnt2=0;
          for (int i = f0; i < nframes; i++) { if (frames[i].count == 2) cnt2++;
              for (int c = 0; c < frames[i].count; c++) { int id = frames[i].contact[c].id, y = frames[i].contact[c].y; if (y<ymin[id]) ymin[id]=y; if (y>ymax[id]) ymax[id]=y;
                  if (last[id] >= 0 && abs(y-last[id]) > 600) jumps++; last[id] = y; } }
          printf("   frames=%d (two-contact frames %d); contact0 y %d..%d, contact1 y %d..%d, jumps>600 units: %d\n", nframes-f0, cnt2, ymin[0], ymax[0], ymin[1], ymax[1], jumps);
          show_frames(f0 + 4 > nframes ? f0 : f0 + 4 ); }
        printf("--- PTP: palm (w=9): confidence off\n");
        { int f0 = nframes; int t0 = 137000; for (int i = 0; i < 8; i++) SEND(3000,3000,200,9,t0+i*12); UP(t0+8*12); show_frames(f0 + 4 > nframes ? f0 : f0 + 4); }
        printf("--- PTP: button only (no finger): left down, left up\n");
        { int f0 = nframes; tpad_data.buttons = 0;
          { uint8_t pk[6] = {0x81,0,0,0xc0,0,0}; for (int j=0;j<6;j++) tpad_rx_byte(&tpad_data, pk[j]); fake_ms = 139000; struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q,&k,0)==0) tpad_handle_packet(&tpad_data,&k); }
          { uint8_t pk[6] = {0x80,0,0,0xc0,0,0}; for (int j=0;j<6;j++) tpad_rx_byte(&tpad_data, pk[j]); fake_ms = 139012; struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q,&k,0)==0) tpad_handle_packet(&tpad_data,&k); }
          show_frames(f0); }
        printf("=== back to mouse mode: events flow again\n"); ptp_on = false; SEND(0,0,0,4,141000); SEND(0,0,0,4,141012);
        { ev_x = ev_y = 0; TOUCH(142000, 400, 3000,3000, 10,0, 4); printf("   cursor in mouse mode: (%ld,%ld)\n", ev_x, ev_y); }
        /* ================= recovery ================= */
        printf("--- recovery: the pad's reset answer 0xAA 0x00 outside a packet asks for a restart\n");
        { atomic_set(&tpad_data.reinit_req, false); tpad_data.skip_prev = 0; tpad_data.win_n = 0;
          tpad_rx_byte(&tpad_data, 0xAA); tpad_rx_byte(&tpad_data, 0x00);
          printf("   reinit_req=%d (must be 1)\n", (int)atomic_get(&tpad_data.reinit_req)); atomic_set(&tpad_data.reinit_req, false); tpad_data.skip_prev = 0; }
        printf("--- recovery: 0xAA 0x00 INSIDE a normal packet does not\n");
        { uint8_t pk[6] = {0x80, 0xAA, 0x00, 0xC0, 0x10, 0x10}; fake_ms = 199000;
          for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[j]);
          printf("   reinit_req=%d (must be 0)\n", (int)atomic_get(&tpad_data.reinit_req));
          struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q, &k, 0) == 0) tpad_handle_packet(&tpad_data, &k); }
        printf("--- recovery: packets stop while a finger is on the pad\n");
        { SEND(3000,3000,120,4,200000);
          printf("   stalled after 100 ms: %d, after 400 ms: %d (must be 0 then 1)\n", tpad_recover_due(&tpad_data, 200100), tpad_recover_due(&tpad_data, 200400));
          SEND(0,0,0,4,200500);
          printf("   finger up, silence 5 s: %d (must be 0)\n", tpad_recover_due(&tpad_data, 205500)); }
        printf("--- recovery: restart while two fingers are down in PTP mode: the host is told that all fingers are up\n");
        { ptp_on = true; SEND(0,0,0,4,210000); SEND(0,0,0,4,210012);
          for (int i = 0; i < 4; i++) { SEND(2000,3000,255,0,211000+i*24); AGM(4000,3000,126,211000+i*24+12); }
          int f0 = nframes; fake_ms = 212000; atomic_set(&tpad_data.rx_touching, true);
          bool ok = tpad_recover(&tpad_data);
          struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q, &k, 0) == 0) tpad_handle_packet(&tpad_data, &k);
          printf("   restart ok=%d (must be 1)\n", ok); show_frames(nframes - 1 > f0 ? nframes - 1 : f0);
          const struct zmk_touchpad_ptp_frame *lf = &frames[nframes - 1];
          printf("   all contacts up after the restart: %d (must be 1)\n", nframes > f0 && lf->count == 2 && !lf->contact[0].tip && !lf->contact[1].tip);
          atomic_set(&tpad_data.reinit_req, true);
          printf("   due right after a restart: %d (must be 0: at most one restart in 5 s)\n", tpad_recover_due(&tpad_data, fake_ms + 100));
          atomic_set(&tpad_data.reinit_req, false); ptp_on = false; SEND(0,0,0,4,213000); }
        /* packet loss: after the queue overflowed, the next position must not move the cursor */
        { SEND(0,0,0,4,214000); SEND(0,0,0,4,214012);
          for (int i = 0; i < 20; i++) SEND(3000+i*5,3000,120,4,214100+i*12);   /* a steady finger */
          fake_ms = 214400;
          for (int i = 0; i < TPAD_PKT_QUEUE_LEN + 8; i++) {                     /* handler stalls: queue overflows */
              uint8_t pk[6] = {0x80, 0x0b, 120, 0xc0, 0xb8 + (i & 7), 0xb8}; for (int j=0;j<6;j++) tpad_rx_byte(&tpad_data, pk[j]); }
          struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q,&k,0)==0) tpad_handle_packet(&tpad_data,&k);
          long before = ev_x; int lost = tpad_data.gap;
          SEND(3600,3000,120,4,214800);  /* +500 units after the gap: must be suppressed */
          printf("   queue overflow flagged: %d (must be 1)\n   cursor movement on the packet after the loss: %ld (must be 0)\n", lost, ev_x - before);
          SEND(0,0,0,4,214900); SEND(0,0,0,4,214912); }
        /* PTP contact matching: the best overall pairing, not the nearest pair first */
        { ptp_on = true; nframes = 0;
          memset(tpad_data.pc, 0, sizeof tpad_data.pc);
          tpad_data.pc[0].active = true; tpad_data.pc[0].x = 2000; tpad_data.pc[0].y = 3000;
          tpad_data.pc[1].active = true; tpad_data.pc[1].x = 2100; tpad_data.pc[1].y = 3000;
          /* contact 0 moves 90 units, contact 1 moves 100: nearest-first would pair point 0 with contact 1 */
          tpad_data.f1.x = 2090; tpad_data.f1.y = 3000; tpad_data.f1.z = 100;
          tpad_data.f2.x = 2200; tpad_data.f2.y = 3000; tpad_data.f2.z = 100; tpad_data.f2.seen = true; tpad_data.f2.ms = 215000;
          tpad_ptp_update(&tpad_data, 2, 215000);
          printf("   matching: point at 2090 -> id%d (must be 0), point at 2200 -> id%d (must be 1)\n",
                 nframes ? frames[nframes-1].contact[0].id : -1, nframes ? frames[nframes-1].contact[1].id : -1);
          ptp_on = false; SEND(0,0,0,4,215100); SEND(0,0,0,4,215112); SEND(0,0,0,4,215124); SEND(0,0,0,4,215136); }
        printf("--- on / off\n");
        { tpad_data.running = true;
          SEND(3000,3000,120,4,216000); SEND(3000,3000,120,4,216012);
          uint8_t pk[6] = {0x91, 0x0b, 120, 0xc0, 0xb8, 0xb8};   /* finger on the pad, left button held */
          fake_ms = 216024; for (int j = 0; j < 6; j++) tpad_rx_byte(&tpad_data, pk[j]);
          struct tpad_pkt k; while (k_msgq_get(&tpad_data.pkt_q,&k,0)==0) tpad_handle_packet(&tpad_data,&k);
          int held = btn_left_down;
          seq_n = 0; seq[0] = 0; f5_count = 0; last_mode = 0xff;
          int presses0 = btn_left_presses;
          zmk_touchpad_set_enabled(false);
          printf("   wish recorded: enabled=%d want_off=%d (must be 0 1)\n", zmk_touchpad_is_enabled(), tpad_want_off());
          fake_ms = 216100; tpad_power_off(&tpad_data);
          while (k_msgq_get(&tpad_data.pkt_q,&k,0)==0) tpad_handle_packet(&tpad_data,&k);
          printf("   off: F5 sent=%d, mode=0x%02X, is_off=%d, left button held before=%d after=%d (must be 1 0xCD 1 1 0)\n",
                 f5_count, last_mode, tpad_data.is_off, held, btn_left_down);
          printf("   SEQ: %s\n", seq);
          printf("   left clicks made by switching off under a finger: %d (must be 0)\n", btn_left_presses - presses0);
          seq_n = 0; seq[0] = 0; last_mode = 0xff; last_agm_arg = 0xff;
          zmk_touchpad_toggle();
          fake_ms = 217000; tpad_power_on(&tpad_data);
          printf("   on: mode=0x%02X agm_arg=0x%02X reporting=%d running=%d is_off=%d (must be 0xC5 0x03 1 1 0)\n",
                 last_mode, last_agm_arg, reporting, tpad_data.running, tpad_data.is_off);
          printf("   SEQ: %s\n", seq);
          zmk_touchpad_set_host_asleep(true);
          printf("   host asleep: want_off=%d, user enabled=%d (must be 1 1)\n", tpad_want_off(), zmk_touchpad_is_enabled());
          zmk_touchpad_set_host_asleep(false); }
        printf("--- end scenarios\n");
    }

    if (getenv("PTPREPLAY")) { ptp_on = true; tpad_data.dev = (const struct device *)&tpad_data; }
    /* 2) replay recorded packets from the probe log */
    if (argc < 3) return 0;
    FILE *f = fopen(argv[1], "r"); char line[512]; const char *want = argv[2];
    char tag[16]; int t; unsigned b[6]; int injected = 0;
    while (fgets(line, sizeof line, f)) {
        char *r = strstr(line, " RAW ");
        if (!r) continue;
        if (sscanf(r, " RAW %15s t=%d | %x %x %x %x %x %x |", tag, &t, &b[0],&b[1],&b[2],&b[3],&b[4],&b[5]) != 8) continue;
        if (strcmp(tag, want)) continue;
        if (strstr(r, "BAD SYNC")) continue;
        if (argc > 3 && !injected && t > atoi(argv[3])) { tpad_rx_byte(&tpad_data, 0xa4); injected = 1; } /* a stray byte: must re-sync */
        fake_ms = t;
        for (int i = 0; i < 6; i++) tpad_rx_byte(&tpad_data, (uint8_t)b[i]);
        struct tpad_pkt pkt;
        while (k_msgq_get(&tpad_data.pkt_q, &pkt, 0) == 0) { printf("[%5u] ", pkt.ms); tpad_handle_packet(&tpad_data, &pkt); }
    }
    if (getenv("PTPREPLAY")) {
        /* summarise runs of identical (count, ids, tips) */
        char prev[128] = ""; int run = 0; int t0 = 0;
        for (int i = 0; i < nframes; i++) { char cur[128] = ""; const struct zmk_touchpad_ptp_frame *f = &frames[i];
            snprintf(cur, sizeof cur, "count=%d", f->count);
            for (int c = 0; c < f->count; c++) { char tmp[40]; snprintf(tmp, sizeof tmp, " id%d:%s", f->contact[c].id, f->contact[c].tip ? "D" : "u"); strcat(cur, tmp); }
            if (strcmp(cur, prev)) { if (run) printf("  %4d frames  %s  (from scan %d)\n", run, prev, t0); strcpy(prev, cur); run = 1; t0 = f->scan_time; } else run++; }
        if (run) printf("  %4d frames  %s\n", run, prev);
        printf("total frames %d\n", nframes);
    }
    printf("END dropped=%u bad_sync=%u skipped=%u\n", tpad_data.dropped, tpad_data.bad_sync, tpad_data.skipped);
    return 0;
}
