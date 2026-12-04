// pico_phone.c: full-duplex WiFi speakerphone (Core 0 = WiFi/DMA, Core 1 = AEC).
// Both boards run the same build. GPIO22 jumper to 3V3 = WiFi access point.

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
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
#include "aec.h"

#define SIM_ECHO    1        // 1 = inject synthetic echo to test AEC without speakers, 0 = real mic only
#define GAIN_SHIFT  3        // DAC playback gain = 2^GAIN_SHIFT

#define WIFI_SSID "picow_audio"
#define WIFI_PASS "password123"
#define AP_ADDR   "192.168.4.1"
#define MAX_TRIES 5
#define UDP_PORT  5004
#define PIN_ROLE  22         // jumper to 3V3 = access point

#define PIN_WS         10
#define PIN_SCK        11    // must be PIN_WS + 1
#define PIN_SD         12
#define PIN_DAC_CS     17
#define PIN_DAC_SCK    18
#define PIN_DAC_TX     19
#define SPI_PORT       spi0
#define PIN_FRAME_TICK 3

#define FRAME_SAMPLES 128
#define FS_HZ         16000
#define SKIP_FRAMES   50     // ~400 ms, covers mic startup zeros
#define RING_FRAMES   16
#define RING_CAP      8      // cap playback latency at ~64 ms
#define RXQ           8      // callback -> main loop queue depth
#define PREFILL       4      // jitter buffer depth before playback starts (32 ms)

#define DAC_CFG_A   0x3000
#define DAC_MID     (DAC_CFG_A | 2048)

#define LINK_TIMEOUT_US  3000000
#define REBOOT_AFTER_US  10000000
#define WDT_MS           8000

typedef struct __attribute__((packed)) {
    uint16_t seq;
    uint32_t tx_us;
} hdr_t;
#define PKT_BYTES (sizeof(hdr_t) + FRAME_SAMPLES * 2)   // 262

// ---------------- Core 0 <-> Core 1 AEC handoff ----------------
typedef struct {
    int16_t far_ref[FRAME_SAMPLES];
    int16_t near[FRAME_SAMPLES];
    int16_t out[FRAME_SAMPLES];
    uint16_t seq;
    uint32_t tx_us;
    uint32_t aec_us;
} aec_job_t;

static aec_job_t aec_job;
static volatile uint32_t aec_req = 0;   // Core 0 sets 1, Core 1 clears 0
static volatile uint32_t aec_done = 0;  // Core 1 sets 1, Core 0 clears 0

static void __not_in_flash_func(core1_entry)(void) {
    aec_init();
    while (true) {
        multicore_fifo_pop_blocking();
        __dmb();
        uint32_t t0 = time_us_32();
        aec_process(aec_job.far_ref, aec_job.near, aec_job.out, FRAME_SAMPLES);
        aec_job.aec_us = time_us_32() - t0;
        __dmb();
        aec_req = 0;
        aec_done = 1;
    }
}

// ---------------- shared state ----------------
static volatile uint32_t peer_ip = 0, last_rx_us = 0;
static volatile uint32_t rx_data = 0, lost = 0;
static volatile uint32_t ring_wr = 0, ring_rd = 0, underruns = 0, overruns = 0;
static volatile bool have_prev = false;
static uint16_t prev_seq;
static dhcp_server_t dhcp;
static bool is_ap;

// ---------------- mic (PIO + DMA ping-pong) ----------------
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
    float div = (float)clock_get_hz(clk_sys) / (FS_HZ * 128.0f);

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
}

// ---------------- receive queue (callback -> main loop) ----------------
static int16_t rxq[RXQ][FRAME_SAMPLES];
static uint8_t rxq_gap[RXQ];
static volatile uint32_t rxq_wr = 0, rxq_rd = 0;

// ---------------- ring (jitter buffer) + DAC ----------------
static uint16_t ring[RING_FRAMES][FRAME_SAMPLES];
static int16_t ring_pcm[RING_FRAMES][FRAME_SAMPLES];   // aligned far-end PCM for AEC
static int16_t played_far[FRAME_SAMPLES];              // last frame popped to DAC
static volatile bool buffering = true;
static uint16_t dac_buf[2][FRAME_SAMPLES];
static int dch[2];

static void ring_push_frame(const int16_t *s) {
    if (ring_wr - ring_rd >= RING_CAP) { overruns++; return; }
    uint32_t idx = ring_wr % RING_FRAMES;
    uint16_t *dst = ring[idx];
    int16_t *pcm = ring_pcm[idx];
    for (int i = 0; i < FRAME_SAMPLES; i++) {
        if (s) {
            pcm[i] = s[i];
            int32_t v = ((int32_t)s[i] * (1 << GAIN_SHIFT)) >> 4;
            if (v > 2047) v = 2047;
            if (v < -2048) v = -2048;
            dst[i] = DAC_CFG_A | (uint16_t)(v + 2048);
        } else {
            pcm[i] = 0;
            dst[i] = DAC_MID;
        }
    }
    __dmb();
    ring_wr++;
}

static void ring_pop_into(uint16_t *dst) {
    uint32_t fill = ring_wr - ring_rd;
    if (buffering && fill >= PREFILL) buffering = false;
    if (!buffering && fill > 0) {
        uint32_t idx = ring_rd % RING_FRAMES;
        for (int i = 0; i < FRAME_SAMPLES; i++) {
            dst[i] = ring[idx][i];
            played_far[i] = ring_pcm[idx][i];
        }
        __dmb();
        ring_rd++;
    } else {
        for (int i = 0; i < FRAME_SAMPLES; i++) {
            dst[i] = DAC_MID;
            played_far[i] = 0;
        }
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
    dma_timer_set_fraction(timer, 2, sys / (FS_HZ / 2));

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

    ring_pop_into(dac_buf[0]);
    ring_pop_into(dac_buf[1]);
    dma_channel_start(dch[0]);
}

// ---------------- UDP receive callback ----------------
static void recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                    const ip_addr_t *addr, u16_t port) {
    uint32_t arr = time_us_32();
    uint32_t sender = ip4_addr_get_u32(ip_2_ip4(addr));
    uint32_t me = ip4_addr_get_u32(netif_ip4_addr(netif_default));
    if (sender != me) {
        peer_ip = sender;
        last_rx_us = arr;
        if (p->tot_len == PKT_BYTES) {
            hdr_t h;
            pbuf_copy_partial(p, &h, sizeof(h), 0);
            bool play = true;
            uint8_t fill = 0;
            if (have_prev) {
                int16_t gap = (int16_t)(h.seq - (uint16_t)(prev_seq + 1));
                if (gap > 0 && gap < 1000) { lost += gap; fill = gap > 3 ? 3 : gap; }
                else if (gap < 0 && gap > -1000) { play = false; }
            }
            if (play) {
                rx_data++;
                prev_seq = h.seq;
                have_prev = true;
                if (rxq_wr - rxq_rd < RXQ) {
                    uint32_t slot = rxq_wr % RXQ;
                    pbuf_copy_partial(p, rxq[slot], sizeof(rxq[slot]), sizeof(hdr_t));
                    rxq_gap[slot] = fill;
                    __dmb();
                    rxq_wr++;
                }
            }
        }
    }
    pbuf_free(p);
}

// ---------------- WiFi helpers ----------------
static int station_join(uint32_t timeout_ms) {
    int err = -1;
    for (int attempt = 1; attempt <= MAX_TRIES && err; attempt++) {
        watchdog_update();
        err = cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASS,
                                                 CYW43_AUTH_WPA2_AES_PSK, timeout_ms);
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
    sleep_ms(3000);

    is_ap = gpio_get(PIN_ROLE);
    printf("CFG role=%s sim_echo=%d gain=%d core1_aec=1\n", is_ap ? "AP" : "STA", SIM_ECHO, GAIN_SHIFT);
    if (watchdog_caused_reboot()) printf("BOOT: after watchdog reset\n");

    if (cyw43_arch_init()) { printf("cyw43 init failed\n"); return 1; }

    if (is_ap) {
        cyw43_arch_enable_ap_mode(WIFI_SSID, WIFI_PASS, CYW43_AUTH_WPA2_AES_PSK);
        ip4_addr_t gw, mask;
        ipaddr_aton(AP_ADDR, &gw);
        IP4_ADDR(&mask, 255, 255, 255, 0);
        dhcp_server_init(&dhcp, &gw, &mask);
    } else {
        cyw43_arch_enable_sta_mode();
        if (station_join(15000)) reboot_now();
    }

    cyw43_wifi_pm(&cyw43_state, cyw43_pm_value(CYW43_NO_POWERSAVE_MODE, 20, 1, 1, 1));

    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ANY_TYPE, UDP_PORT);
    udp_recv(pcb, recv_cb, NULL);
    cyw43_arch_lwip_end();

    multicore_launch_core1(core1_entry);
    mic_init();
    dac_init();

    uint32_t last_print = time_us_32(), last_hello = 0, dead_since = 0;
    uint32_t tx_ok = 0, tx_err = 0, last_rx = 0, seen = 0, mic_missed = 0, aec_drop = 0, aec_max = 0;
    int32_t in_peak = 0, out_peak = 0;
    bool dead = false;
#if SIM_ECHO
    int16_t echo_dly[16] = {0};
    int echo_idx = 0;
#endif

    watchdog_enable(WDT_MS, 1);

    while (true) {
        watchdog_update();
        uint32_t now_us = time_us_32();

        // ---- link watchdog ----
        if (peer_ip != 0 && (int32_t)(now_us - last_rx_us) > LINK_TIMEOUT_US) {
            printf("LINK DEAD, restarting discovery\n");
            cyw43_arch_lwip_begin();
            peer_ip = 0;
            have_prev = false;
            rxq_rd = rxq_wr;
            cyw43_arch_lwip_end();
            if (!is_ap && cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
                if (station_join(6000)) reboot_now();
            }
            dead = true;
            dead_since = last_print = time_us_32();
            continue;
        }
        if (dead && peer_ip != 0) { printf("link recovered\n"); dead = false; }
        if (dead && peer_ip == 0 && (now_us - dead_since) > REBOOT_AFTER_US) reboot_now();

        // ---- discovery hello ----
        if (peer_ip == 0 && now_us - last_hello >= 1000000u) {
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

        // ---- RX: drain callback queue into DAC jitter buffer ----
        while (rxq_rd != rxq_wr) {
            uint32_t slot = rxq_rd % RXQ;
            for (int k = 0; k < rxq_gap[slot]; k++) ring_push_frame(NULL);
            ring_push_frame(rxq[slot]);
            __dmb();
            rxq_rd++;
        }

        // ---- TX Step 1: submit new mic frame to Core 1 ----
        uint32_t n = mic_frames;
        if (n != seen) {
            if (n - seen > 1) mic_missed += n - seen - 1;
            const int32_t *b = mic_buf[(n - 1) & 1];
            seen = n;

            if (seen > SKIP_FRAMES && peer_ip != 0) {
                if (aec_req || aec_done) {
                    aec_drop++;
                } else {
                    memcpy(aec_job.far_ref, played_far, sizeof(aec_job.far_ref));
                    for (int i = 0; i < FRAME_SAMPLES; i++) {
                        int32_t s24 = ((int32_t)((uint32_t)b[i] << 1)) >> 8;
                        int32_t v = s24 >> 8;
#if SIM_ECHO
                        int16_t delayed = echo_dly[echo_idx];
                        echo_dly[echo_idx] = aec_job.far_ref[i];
                        if (++echo_idx >= 16) echo_idx = 0;
                        v += delayed >> 1;
                        if (v > 32767) v = 32767;
                        if (v < -32768) v = -32768;
#endif
                        aec_job.near[i] = (int16_t)v;
                        int32_t a = v < 0 ? -v : v;
                        if (a > in_peak) in_peak = a;
                    }
                    aec_job.seq = (uint16_t)n;
                    aec_job.tx_us = now_us;
                    __dmb();
                    aec_req = 1;
                    multicore_fifo_push_timeout_us(1, 0);
                }
            }
        }

        // ---- TX Step 2: send finished AEC frame from Core 1 over UDP ----
        if (aec_done) {
            __dmb();
            if (aec_job.aec_us > aec_max) aec_max = aec_job.aec_us;
            for (int i = 0; i < FRAME_SAMPLES; i++) {
                int32_t a = aec_job.out[i] < 0 ? -aec_job.out[i] : aec_job.out[i];
                if (a > out_peak) out_peak = a;
            }
            if (peer_ip != 0) {
                uint8_t pkt[PKT_BYTES];
                hdr_t h = { .seq = aec_job.seq, .tx_us = aec_job.tx_us };
                memcpy(pkt, &h, sizeof(h));
                memcpy(pkt + sizeof(h), aec_job.out, FRAME_SAMPLES * sizeof(int16_t));

                ip_addr_t dst;
                ip_addr_set_ip4_u32(&dst, peer_ip);
                cyw43_arch_lwip_begin();
                struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PKT_BYTES, PBUF_RAM);
                err_t e = ERR_MEM;
                if (p) {
                    memcpy(p->payload, pkt, PKT_BYTES);
                    e = udp_sendto(pcb, p, &dst, UDP_PORT);
                    pbuf_free(p);
                }
                cyw43_arch_lwip_end();
                if (e == ERR_OK) tx_ok++; else tx_err++;
            }
            __dmb();
            aec_done = 0;
        }

        // ---- 1 Hz heartbeat ----
        if (now_us - last_print >= 1000000u) {
            last_print = now_us;
            uint32_t rc2 = rx_data;
            printf("S tx=%lu err=%lu rx=%lu d=%lu lost=%lu ring=%lu under=%lu over=%lu micmiss=%lu aecdrop=%lu in=%ld out=%ld aec=%lu\n",
                   (unsigned long)tx_ok, (unsigned long)tx_err, (unsigned long)rc2,
                   (unsigned long)(rc2 - last_rx), (unsigned long)lost,
                   (unsigned long)(ring_wr - ring_rd), (unsigned long)underruns,
                   (unsigned long)overruns, (unsigned long)mic_missed,
                   (unsigned long)aec_drop, (long)in_peak, (long)out_peak,
                   (unsigned long)aec_max);
            last_rx = rc2;
            in_peak = 0; out_peak = 0; aec_max = 0;
        }
    }
}