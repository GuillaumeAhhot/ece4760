// pico_phone.c: WiFi audio link. One file for one-way TX, one-way RX, or full duplex.
// In DUPLEX mode both boards run the SAME build. GPIO22 jumper to 3V3 = WiFi access point.

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "dhcpserver.h"
#include "i2s_in.pio.h"

// ===== flags: change ONE thing per run. The CFG line at boot records them =====
#define MODE_TX     1
#define MODE_RX     2
#define MODE_DUPLEX 3
#define AUDIO_MODE  MODE_DUPLEX
#define USE_MIC     1    // 1 = real mic samples, 0 = test pattern (receiver verifies it, no mic needed)
#define USE_DAC     1    // 1 = run the DAC (nothing needs to be plugged in)
#define CFG_LED     0    // 1 = blink LED via cyw43_arch_gpio_put every 500 ms
#define CFG_PM      2    // 0 = driver default, 1 = performance, 2 = no powersave
#define CFG_RSSI    0    // 1 = station reads its RSSI once per stats line
#define PRINT_EVERY_S 1  // stats print period in seconds
#define GAIN_SHIFT  3    // playback gain = 2^GAIN_SHIFT. Keep low.
// ==============================================================================

#define DO_TX   ((AUDIO_MODE) & 1)
#define DO_RX   ((AUDIO_MODE) & 2)
#define MIC_ON  (DO_TX && USE_MIC)
#define DAC_ON  (DO_RX && USE_DAC)

#define WIFI_SSID "picow_audio"
#define WIFI_PASS "password123"
#define AP_ADDR   "192.168.4.1"
#define MAX_TRIES 5
#define UDP_PORT  5004
#define PIN_ROLE  22                 // jumper to 3V3 = access point
#define PIN_TRIG  4                  // scope trigger: pulses on a failed or slow send

#define PIN_WS   10
#define PIN_SCK  11                  // must be PIN_WS + 1
#define PIN_SD   12
#define PIN_DAC_CS   17
#define PIN_DAC_SCK  18
#define PIN_DAC_TX   19
#define SPI_PORT spi0
#define PIN_FRAME_TICK 3

#define FRAME_SAMPLES 128
#define FS_HZ         16000
#define SKIP_FRAMES   50             // ~400 ms, covers mic startup zeros
#define RING_FRAMES   16
#define RING_CAP      8              // cap playback latency at ~64 ms
#define RXQ           8              // callback -> main loop queue depth
#define PREFILL       4              // jitter buffer depth before playback starts (32 ms)
#define PERIOD_US     8000
#define SLOW_SEND_US  5000

#define DAC_CFG_A   0x3000
#define DAC_MID     (DAC_CFG_A | 2048)

#define LINK_TIMEOUT_US  3000000
#define REBOOT_AFTER_US  10000000
#define WDT_MS           8000

typedef struct __attribute__((packed)) {
    uint16_t seq;                    // low 16 bits of the frame counter
    uint32_t tx_us;                  // sender clock, used only for jitter
} hdr_t;                             // followed by FRAME_SAMPLES int16 samples
#define PKT_BYTES (sizeof(hdr_t) + FRAME_SAMPLES * 2)   // 262

// known test pattern: depends only on the frame number and sample index
static inline int16_t pat(uint16_t seq, int i) {
    return (int16_t)((((int)(((uint32_t)seq * 131u + (uint32_t)i * 7u) & 0xFF)) - 128) * 8);
}

// ---------------- AEC hook (partner drops DSP here) ----------------
static int16_t last_far[FRAME_SAMPLES];

static void aec_process(const int16_t *far_end, const int16_t *near_end, int16_t *out, int n) {
    (void)far_end;
    memcpy(out, near_end, (size_t)n * sizeof(int16_t));
}

// ---------------- shared state ----------------
static volatile uint32_t peer_ip = 0, last_rx_us = 0;
static volatile uint32_t rx_data = 0, lost = 0, reord = 0, resyncs = 0, bad_len = 0;
static volatile uint32_t jitter_us = 0, max_gap_us = 0;
static volatile uint32_t ring_wr = 0, ring_rd = 0, underruns = 0, overruns = 0;
static volatile uint32_t rxq_drop = 0, bad_frames = 0;
static volatile bool have_prev = false;
static uint16_t prev_seq;
static uint32_t prev_arr, prev_tx;
static dhcp_server_t dhcp;
static bool is_ap;

static void trig(void) { gpio_put(PIN_TRIG, 1); busy_wait_us(50); gpio_put(PIN_TRIG, 0); }

// ---------------- mic (PIO + DMA ping-pong) ----------------
#if MIC_ON
static PIO pio;
static uint sm;
static int32_t mic_buf[2][FRAME_SAMPLES];
static int mch[2];
static volatile uint32_t mic_frames = 0;

static void mic_isr(void) {
    for (int i = 0; i < 2; i++) {
        if (dma_channel_get_irq0_status(mch[i])) {
            dma_channel_acknowledge_irq0(mch[i]);
            dma_channel_set_write_addr(mch[i], mic_buf[i], false);
            gpio_xor_mask(1u << PIN_FRAME_TICK);
            mic_frames++;
        }
    }
}

static void mic_init(void) {
    gpio_init(PIN_FRAME_TICK);
    gpio_set_dir(PIN_FRAME_TICK, GPIO_OUT);
    uint32_t sys = clock_get_hz(clk_sys);
    float div = (float)sys / (FS_HZ * 128.0f);

    uint off;
    bool ok = pio_claim_free_sm_and_add_program(&i2s_in_program, &pio, &sm, &off);
    hard_assert(ok);
    pio_sm_config c = i2s_in_program_get_default_config(off);
    sm_config_set_in_pins(&c, PIN_SD);
    sm_config_set_sideset_pins(&c, PIN_WS);
    sm_config_set_in_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, div);
    pio_gpio_init(pio, PIN_SD);
    pio_gpio_init(pio, PIN_WS);
    pio_gpio_init(pio, PIN_SCK);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_SD, 1, false);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_WS, 2, true);
    pio_sm_init(pio, sm, off, &c);

    mch[0] = dma_claim_unused_channel(true);
    mch[1] = dma_claim_unused_channel(true);
    for (int i = 0; i < 2; i++) {
        dma_channel_config d = dma_channel_get_default_config(mch[i]);
        channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
        channel_config_set_read_increment(&d, false);
        channel_config_set_write_increment(&d, true);
        channel_config_set_dreq(&d, pio_get_dreq(pio, sm, false));
        channel_config_set_chain_to(&d, mch[1 - i]);
        dma_channel_configure(mch[i], &d, mic_buf[i], &pio->rxf[sm], FRAME_SAMPLES, false);
        dma_channel_set_irq0_enabled(mch[i], true);
    }
    irq_add_shared_handler(DMA_IRQ_0, mic_isr, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_0, true);
    dma_channel_start(mch[0]);
    pio_sm_set_enabled(pio, sm, true);
    printf("mic started, PIO div=%.5f\n", div);
}
#endif

// ---------------- receive queue (callback -> main loop) ----------------
#if DO_RX
static int16_t rxq[RXQ][FRAME_SAMPLES];
static uint16_t rxq_seq[RXQ];
static uint8_t rxq_gap[RXQ];                          // silent frames to insert before this one
static volatile uint32_t rxq_wr = 0, rxq_rd = 0;
#endif

// ---------------- ring (jitter buffer) + DAC ----------------
#if DAC_ON
static uint16_t ring[RING_FRAMES][FRAME_SAMPLES];
static volatile bool buffering = true;
static uint16_t dac_buf[2][FRAME_SAMPLES];
static int dch[2];

// producer (main loop): s == NULL pushes a silent frame
static void ring_push_frame(const int16_t *s) {
    if (ring_wr - ring_rd >= RING_CAP) { overruns++; return; }
    uint16_t *dst = ring[ring_wr % RING_FRAMES];
    for (int i = 0; i < FRAME_SAMPLES; i++) {
        if (s) {
            int32_t v = ((int32_t)s[i] * (1 << GAIN_SHIFT)) >> 4;   // 16-bit -> 12-bit with gain
            if (v > 2047) v = 2047;
            if (v < -2048) v = -2048;
            dst[i] = DAC_CFG_A | (uint16_t)(v + 2048);
        } else {
            dst[i] = DAC_MID;
        }
    }
    __dmb();
    ring_wr++;                                        // publish last
}

// consumer (DMA ISR)
static void ring_pop_into(uint16_t *dst) {
    uint32_t fill = ring_wr - ring_rd;
    if (buffering && fill >= PREFILL) buffering = false;
    if (!buffering && fill > 0) {
        for (int i = 0; i < FRAME_SAMPLES; i++) dst[i] = ring[ring_rd % RING_FRAMES][i];
        __dmb();
        ring_rd++;
    } else {
        for (int i = 0; i < FRAME_SAMPLES; i++) dst[i] = DAC_MID;
        if (!buffering) { underruns++; buffering = true; }
    }
}

static void dac_isr(void) {
    for (int i = 0; i < 2; i++) {
        if (dma_channel_get_irq1_status(dch[i])) {
            dma_channel_acknowledge_irq1(dch[i]);
            dma_channel_set_read_addr(dch[i], dac_buf[i], false);
            ring_pop_into(dac_buf[i]);
        }
    }
}

static void dac_init(void) {
    uint32_t sys = clock_get_hz(clk_sys);
    spi_init(SPI_PORT, 10 * 1000 * 1000);
    spi_set_format(SPI_PORT, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(PIN_DAC_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_DAC_TX, GPIO_FUNC_SPI);
    gpio_set_function(PIN_DAC_CS, GPIO_FUNC_SPI);

    int timer = dma_claim_unused_timer(true);
    uint32_t den = sys / (FS_HZ / 2);
    dma_timer_set_fraction(timer, 2, den);

    dch[0] = dma_claim_unused_channel(true);
    dch[1] = dma_claim_unused_channel(true);
    for (int i = 0; i < 2; i++) {
        dma_channel_config d = dma_channel_get_default_config(dch[i]);
        channel_config_set_transfer_data_size(&d, DMA_SIZE_16);
        channel_config_set_read_increment(&d, true);
        channel_config_set_write_increment(&d, false);
        channel_config_set_dreq(&d, dma_get_timer_dreq(timer));
        channel_config_set_chain_to(&d, dch[1 - i]);
        dma_channel_configure(dch[i], &d, &spi_get_hw(SPI_PORT)->dr, dac_buf[i],
                              FRAME_SAMPLES, false);
        dma_channel_set_irq1_enabled(dch[i], true);
    }
    irq_add_shared_handler(DMA_IRQ_1, dac_isr, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);

    ring_pop_into(dac_buf[0]);                        // silence until PREFILL frames queued
    ring_pop_into(dac_buf[1]);
    dma_channel_start(dch[0]);
    printf("DAC started, timer rate=%llu Hz\n", (unsigned long long)sys * 2 / den);
}
#endif

// ---------------- UDP receive: stats + copy into queue (no audio math here) ----------------
static void recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                    const ip_addr_t *addr, u16_t port) {
    uint32_t arr = time_us_32();
    uint32_t sender = ip4_addr_get_u32(ip_2_ip4(addr));
    uint32_t me = ip4_addr_get_u32(netif_ip4_addr(netif_default));
    if (sender != me) {
        peer_ip = sender;                             // any packet tells us the peer
        last_rx_us = arr;
        if (p->tot_len == PKT_BYTES) {
            hdr_t h;
            pbuf_copy_partial(p, &h, sizeof(h), 0);
            bool play = true;
            uint8_t fill = 0;
            if (have_prev) {
                int16_t gap = (int16_t)(h.seq - (uint16_t)(prev_seq + 1));
                if (gap > 0 && gap < 1000) { lost += gap; fill = gap > 3 ? 3 : gap; }
                else if (gap < 0 && gap > -1000) { reord++; play = false; }
                else if (gap != 0) resyncs++;
                if (play && gap > -1000 && gap < 1000) {
                    int32_t d = (int32_t)((arr - prev_arr) - (h.tx_us - prev_tx));
                    uint32_t ad = d < 0 ? (uint32_t)-d : (uint32_t)d;
                    jitter_us += ((int32_t)ad - (int32_t)jitter_us) / 16;
                    if (arr - prev_arr > max_gap_us) max_gap_us = arr - prev_arr;
                }
            }
            if (play) {
                rx_data++;
                prev_seq = h.seq; prev_arr = arr; prev_tx = h.tx_us; have_prev = true;
#if DO_RX
                if (rxq_wr - rxq_rd < RXQ) {
                    uint32_t slot = rxq_wr % RXQ;
                    pbuf_copy_partial(p, rxq[slot], sizeof(rxq[slot]), sizeof(hdr_t));
                    rxq_seq[slot] = h.seq;
                    rxq_gap[slot] = fill;
                    __dmb();
                    rxq_wr++;
                } else {
                    rxq_drop++;
                }
#endif
                (void)fill;
            }
        } else if (p->tot_len != 5) {
            bad_len++;                                // 5 bytes = hello
        }
    }
    pbuf_free(p);
}

// ---------------- WiFi helpers ----------------
static int station_join(uint32_t timeout_ms) {
    int err = -1;
    for (int attempt = 1; attempt <= MAX_TRIES && err; attempt++) {
        watchdog_update();
        printf("Connect attempt %d to %s ...\n", attempt, WIFI_SSID);
        err = cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASS,
                                                 CYW43_AUTH_WPA2_AES_PSK, timeout_ms);
        if (err) printf("  failed, error %d\n", err);
    }
    return err;
}

static void reboot_now(void) {
    watchdog_reboot(0, 0, 100);
    while (true) tight_loop_contents();
}

int main(void) {
    stdio_init_all();
    gpio_init(PIN_ROLE); gpio_set_dir(PIN_ROLE, GPIO_IN); gpio_pull_down(PIN_ROLE);
    gpio_init(PIN_TRIG); gpio_set_dir(PIN_TRIG, GPIO_OUT);
    sleep_ms(3000);

    is_ap = gpio_get(PIN_ROLE);
    printf("CFG mode=%d mic=%d dac=%d led=%d pm=%d rssi=%d print_s=%d role=%s pkt=%d gain=%d\n",
           AUDIO_MODE, USE_MIC, USE_DAC, CFG_LED, CFG_PM, CFG_RSSI, PRINT_EVERY_S,
           is_ap ? "AP" : "STA", (int)PKT_BYTES, GAIN_SHIFT);
    if (watchdog_caused_reboot()) printf("BOOT: after watchdog reset\n");

    if (cyw43_arch_init()) { printf("cyw43 init failed\n"); return 1; }

    if (is_ap) {
        cyw43_arch_enable_ap_mode(WIFI_SSID, WIFI_PASS, CYW43_AUTH_WPA2_AES_PSK);
        ip4_addr_t gw, mask;
        ipaddr_aton(AP_ADDR, &gw);
        IP4_ADDR(&mask, 255, 255, 255, 0);
        dhcp_server_init(&dhcp, &gw, &mask);
        printf("WIFI: access point, ssid=%s, ip=%s\n", WIFI_SSID, AP_ADDR);
    } else {
        cyw43_arch_enable_sta_mode();
        if (station_join(15000)) { printf("giving up, rebooting\n"); reboot_now(); }
        printf("WIFI: station, my IP: %s\n", ip4addr_ntoa(netif_ip4_addr(netif_default)));
    }

#if CFG_PM == 1
    cyw43_wifi_pm(&cyw43_state, CYW43_PERFORMANCE_PM);
#elif CFG_PM == 2
    cyw43_wifi_pm(&cyw43_state, cyw43_pm_value(CYW43_NO_POWERSAVE_MODE, 20, 1, 1, 1));
#endif

    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, UDP_PORT);
    udp_recv(pcb, recv_cb, NULL);
    cyw43_arch_lwip_end();

#if MIC_ON
    mic_init();                                       // after WiFi is up
#endif
#if DAC_ON
    dac_init();
#endif

    uint32_t last_print = time_us_32(), last_hello = 0, last_blink = 0, prev_loop = 0, print_us = 0;
    uint32_t fake_next = time_us_32(), fake_n = 0;    // 8 ms timer frames when USE_MIC 0
    uint32_t tx_ok = 0, tx_err = 0, last_rx = 0, dead_events = 0, dead_since = 0;
    uint32_t seen = 0, mic_missed = 0;
    uint32_t send_max = 0, slow_sends = 0, led_max = 0, loop_max = 0, aec_max = 0;
    int32_t mpeak = 0, rpeak = 0;
    int last_err = 0;
    int8_t my_rssi = 0;
    bool dead = false, led = false;

    watchdog_enable(WDT_MS, 1);

    while (true) {
        watchdog_update();
        uint32_t now_us = time_us_32();
        if (prev_loop && now_us - prev_loop > loop_max) loop_max = now_us - prev_loop;
        prev_loop = now_us;

        // ---- link watchdog ----
        if (peer_ip != 0 && (int32_t)(now_us - last_rx_us) > LINK_TIMEOUT_US) {
            printf("LINK DEAD, restarting discovery\n");
            dead_events++;
            cyw43_arch_lwip_begin();
            peer_ip = 0;
            have_prev = false;
#if DO_RX
            rxq_rd = rxq_wr;
#endif
            cyw43_arch_lwip_end();
            if (!is_ap && cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
                printf("station link down, rejoining\n");
                if (station_join(6000)) { printf("rejoin failed, rebooting\n"); reboot_now(); }
            }
            dead = true;
            dead_since = last_print = fake_next = time_us_32();
            prev_loop = 0;
            continue;
        }
        if (dead && peer_ip != 0) { printf("link recovered\n"); dead = false; }
        if (dead && peer_ip == 0 && (now_us - dead_since) > REBOOT_AFTER_US) {
            printf("no recovery after 10 s, rebooting\n");
            reboot_now();
        }

        // ---- hello: until the peer is known (RX-only boards keep saying hello so a TX board can find them) ----
#if AUDIO_MODE == MODE_RX
        bool want_hello = true;
        uint32_t hello_period = 500000;
#else
        bool want_hello = (peer_ip == 0);
        uint32_t hello_period = 1000000;
#endif
        if (want_hello && now_us - last_hello >= hello_period) {
            last_hello = now_us;
            cyw43_arch_lwip_begin();
            struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, 5, PBUF_RAM);
            if (p) {
                memcpy(p->payload, "hello", 5);
                udp_sendto(pcb, p, IP_ADDR_BROADCAST, UDP_PORT);
                pbuf_free(p);
            }
            cyw43_arch_lwip_end();
        }

        // ---- RX: drain the callback queue (verify pattern, convert, push into the ring) ----
#if DO_RX
        while (rxq_rd != rxq_wr) {
            uint32_t slot = rxq_rd % RXQ;
            for (int i = 0; i < FRAME_SAMPLES; i++) {
                int32_t a = rxq[slot][i];
                if (a < 0) a = -a;
                if (a > rpeak) rpeak = a;
            }
            memcpy(last_far, rxq[slot], sizeof(last_far));
#if !USE_MIC
            for (int i = 0; i < FRAME_SAMPLES; i++) {
                if (rxq[slot][i] != pat(rxq_seq[slot], i)) { bad_frames++; break; }
            }
#endif
#if DAC_ON
            for (int k = 0; k < rxq_gap[slot]; k++) ring_push_frame(NULL);
#if USE_MIC
            ring_push_frame(rxq[slot]);
#else
            ring_push_frame(NULL);                    // pattern data: play silence, DAC load stays real
#endif
#endif
            __dmb();
            rxq_rd++;
        }
#endif

        // ---- TX: one packet per frame (mic frame, or an 8 ms timer tick for the pattern test) ----
#if DO_TX
        bool ready = false;
        uint32_t fn = 0;
        const int32_t *b = NULL;
#if MIC_ON
        uint32_t n = mic_frames;
        if (n != seen) {
            if (n - seen > 1) mic_missed += n - seen - 1;
            b = mic_buf[(n - 1) & 1];
            seen = n;
            fn = n;
            ready = (seen > SKIP_FRAMES);
        }
#else
        if ((int32_t)(now_us - fake_next) >= 0) {
            if ((int32_t)(now_us - fake_next) > 4 * PERIOD_US) fake_next = now_us;
            fake_next += PERIOD_US;
            fn = ++fake_n;
            ready = true;
        }
#endif
        if (ready && peer_ip != 0) {
            uint8_t pkt[PKT_BYTES];
            hdr_t h = { .seq = (uint16_t)fn, .tx_us = now_us };
            memcpy(pkt, &h, sizeof(h));
            int16_t *s = (int16_t *)(pkt + sizeof(h));
            if (b) {
                int16_t near[FRAME_SAMPLES];
                for (int i = 0; i < FRAME_SAMPLES; i++) {
                    int32_t s24 = ((int32_t)((uint32_t)b[i] << 1)) >> 8;
                    int16_t v = (int16_t)(s24 >> 8);
                    near[i] = v;
                    int32_t a = v < 0 ? -v : v;
                    if (a > mpeak) mpeak = a;
                }
                uint32_t ta = time_us_32();
                aec_process(last_far, near, s, FRAME_SAMPLES);
                uint32_t da = time_us_32() - ta;
                if (da > aec_max) aec_max = da;
            } else {
                for (int i = 0; i < FRAME_SAMPLES; i++) s[i] = pat(h.seq, i);
            }
            ip_addr_t dst; ip_addr_set_ip4_u32(&dst, peer_ip);
            uint32_t t0 = time_us_32();               // includes waiting for the driver lock
            cyw43_arch_lwip_begin();
            struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PKT_BYTES, PBUF_RAM);
            err_t e = -99;                            // -99 = pbuf_alloc failed
            if (p) {
                memcpy(p->payload, pkt, PKT_BYTES);
                e = udp_sendto(pcb, p, &dst, UDP_PORT);
                pbuf_free(p);
            }
            cyw43_arch_lwip_end();
            uint32_t dt = time_us_32() - t0;
            if (dt > send_max) send_max = dt;
            if (e == ERR_OK) tx_ok++; else { tx_err++; last_err = e; }
            if (e != ERR_OK || dt > SLOW_SEND_US) { slow_sends++; trig(); }
        }
#endif

        // ---- stats line (same S format as wifi_diag, plus audio fields and pr = last printf time) ----
        if (now_us - last_print >= PRINT_EVERY_S * 1000000u) {
            last_print = now_us;
#if CFG_RSSI
            if (!is_ap) {
                int32_t r;
                if (cyw43_wifi_get_rssi(&cyw43_state, &r) == 0) my_rssi = (int8_t)r;
            }
#endif
            cyw43_arch_lwip_begin();
            uint32_t rc2 = rx_data;
            uint32_t mg = max_gap_us;
            max_gap_us = 0;
            cyw43_arch_lwip_end();

            uint32_t t0 = time_us_32();
            printf("S t=%lu tx=%lu err=%lu lasterr=%d rx=%lu d=%lu lost=%lu reord=%lu resync=%lu bad=%lu "
                   "jit=%.2f maxgap=%.1f smax=%.1f slow=%lu ledmax=%.1f loopmax=%.1f pr=%.1f rssi=%d "
                   "ring=%lu under=%lu over=%lu qdrop=%lu micmiss=%lu dead=%lu mpeak=%ld rpeak=%ld aec=%lu\n",
                   (unsigned long)to_ms_since_boot(get_absolute_time()),
                   (unsigned long)tx_ok, (unsigned long)tx_err, last_err,
                   (unsigned long)rc2, (unsigned long)(rc2 - last_rx),
                   (unsigned long)lost, (unsigned long)reord, (unsigned long)resyncs,
                   (unsigned long)bad_frames,
                   jitter_us / 1000.0f, mg / 1000.0f, send_max / 1000.0f,
                   (unsigned long)slow_sends, led_max / 1000.0f, loop_max / 1000.0f,
                   print_us / 1000.0f, (int)my_rssi,
                   (unsigned long)(ring_wr - ring_rd), (unsigned long)underruns,
                   (unsigned long)overruns, (unsigned long)rxq_drop,
                   (unsigned long)mic_missed, (unsigned long)dead_events,
                   (long)mpeak, (long)rpeak, (unsigned long)aec_max);
            print_us = time_us_32() - t0;             // how long this printf blocked
            last_rx = rc2;
            send_max = 0; led_max = 0; loop_max = 0; aec_max = 0;
            mpeak = 0; rpeak = 0;
        }

#if CFG_LED
        if (now_us - last_blink >= 500000u) {
            last_blink = now_us;
            led = !led;
            uint32_t t0 = time_us_32();
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
            uint32_t dt = time_us_32() - t0;
            if (dt > led_max) led_max = dt;
        }
#endif
    }
}