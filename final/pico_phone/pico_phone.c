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
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "tusb.h"
#include "dhcpserver.h"
#include "i2s_in.pio.h"
#include "aec.h"

#define SIM_ECHO    1        // 1 = synthetic echo for testing without speakers, 0 = real mic only
#define USB_STREAM  1        // 1 = binary stream for vis.py, 0 = 1 Hz text stats for wlog.py
#define GAIN_SHIFT  3        // DAC playback gain = 2^GAIN_SHIFT

#define WIFI_SSID   "picow_audio"
#define WIFI_PASS   "password123"
#define AP_ADDR     "192.168.4.1"
#define UDP_PORT    5004
#define PIN_ROLE    22       // jumper to 3V3 = access point

#define PIN_WS      10
#define PIN_SCK     11       // must be PIN_WS + 1
#define PIN_SD      12
#define PIN_DAC_CS  17
#define PIN_DAC_SCK 18
#define PIN_DAC_TX  19
#define SPI_PORT    spi0

#define FRAME_SAMPLES 128
#define FS_HZ         16000
#define SKIP_FRAMES   50     // ~400 ms, covers mic startup zeros
#define RING_FRAMES   8      // jitter buffer depth (~64 ms max latency)
#define PREFILL       4      // frames buffered before playback starts (32 ms)
#define RXQ           8      // recv_cb -> main loop queue depth

#define DAC_CFG_A   0x3000
#define DAC_MID     (DAC_CFG_A | 2048)
#define LINK_TIMEOUT_US 3000000

#define PKT_BYTES   (sizeof(uint16_t) + FRAME_SAMPLES * sizeof(int16_t)) // 258

// ---------------- Core 0 <-> Core 1 AEC handoff ----------------
enum { AEC_IDLE = 0, AEC_BUSY = 1, AEC_DONE = 2 };

static struct {
    int16_t far_ref[FRAME_SAMPLES];
    int16_t near[FRAME_SAMPLES];
    int16_t out[FRAME_SAMPLES];
    uint16_t seq;
    uint32_t aec_us;
} aec_job;

static volatile uint8_t aec_state = AEC_IDLE;

static void __not_in_flash_func(core1_entry)(void) {
    aec_init();
    while (true) {
        multicore_fifo_pop_blocking();
        __dmb();
        uint32_t t0 = time_us_32();
        aec_process(aec_job.far_ref, aec_job.near, aec_job.out, FRAME_SAMPLES);
        aec_job.aec_us = time_us_32() - t0;
        __dmb();
        aec_state = AEC_DONE;
    }
}

// ---------------- shared link state ----------------
static volatile uint32_t peer_ip = 0, last_rx_us = 0;
static volatile uint32_t rx_data = 0, lost = 0;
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
            mic_frames++;
        }
    }
}

static void mic_init(void) {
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

// ---------------- RX queue + DAC jitter buffer ----------------
static int16_t rxq[RXQ][FRAME_SAMPLES];
static uint8_t rxq_gap[RXQ];
static volatile uint32_t rxq_wr = 0, rxq_rd = 0;

static uint16_t ring[RING_FRAMES][FRAME_SAMPLES];
static int16_t  ring_pcm[RING_FRAMES][FRAME_SAMPLES]; // aligned far-end PCM for AEC
static int16_t  played_far[FRAME_SAMPLES];            // last frame popped to DAC
static volatile uint32_t ring_wr = 0, ring_rd = 0;
static volatile bool buffering = true;
static uint16_t dac_buf[2][FRAME_SAMPLES];
static int dch[2];

static void ring_push_frame(const int16_t *s) {
    if (ring_wr - ring_rd >= RING_FRAMES) return;
    uint32_t idx = ring_wr % RING_FRAMES;
    for (int i = 0; i < FRAME_SAMPLES; i++) {
        if (s) {
            ring_pcm[idx][i] = s[i];
            int32_t v = ((int32_t)s[i] * (1 << GAIN_SHIFT)) >> 4;
            if (v > 2047) v = 2047;
            if (v < -2048) v = -2048;
            ring[idx][i] = DAC_CFG_A | (uint16_t)(v + 2048);
        } else {
            ring_pcm[idx][i] = 0;
            ring[idx][i] = DAC_MID;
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
        buffering = true;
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
    uint32_t sender = ip4_addr_get_u32(ip_2_ip4(addr));
    uint32_t me = ip4_addr_get_u32(netif_ip4_addr(netif_default));
    if (sender != me) {
        peer_ip = sender;
        last_rx_us = time_us_32();
        if (p->tot_len == PKT_BYTES) {
            uint16_t seq;
            pbuf_copy_partial(p, &seq, sizeof(seq), 0);
            bool play = true;
            uint8_t fill = 0;
            if (have_prev) {
                int16_t gap = (int16_t)(seq - (uint16_t)(prev_seq + 1));
                if (gap > 0 && gap < 1000) { lost += gap; fill = gap > 3 ? 3 : gap; }
                else if (gap < 0 && gap > -1000) { play = false; }
            }
            if (play) {
                rx_data++;
                prev_seq = seq;
                have_prev = true;
                if (rxq_wr - rxq_rd < RXQ) {
                    uint32_t slot = rxq_wr % RXQ;
                    pbuf_copy_partial(p, rxq[slot], sizeof(rxq[slot]), sizeof(seq));
                    rxq_gap[slot] = fill;
                    __dmb();
                    rxq_wr++;
                }
            }
        }
    }
    pbuf_free(p);
}

static void station_join(void) {
    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASS,
                                              CYW43_AUTH_WPA2_AES_PSK, 10000)) {
        printf("WiFi connect failed, retrying...\n");
    }
}

#if USB_STREAM
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t aec_us;
    uint16_t lost;
    uint16_t micmiss;
    uint16_t ring;
    int16_t  far_ref[FRAME_SAMPLES];
    int16_t  near[FRAME_SAMPLES];
    int16_t  out[FRAME_SAMPLES];
} vis_pkt_t;
_Static_assert(CFG_TUD_CDC_TX_BUFSIZE >= sizeof(vis_pkt_t),
               "USB CDC TX buffer is too small for a visualizer packet");
#endif

int main(void) {
    stdio_init_all();
    gpio_init(PIN_ROLE); gpio_set_dir(PIN_ROLE, GPIO_IN); gpio_pull_down(PIN_ROLE);
    sleep_ms(3000);

    is_ap = gpio_get(PIN_ROLE);
    printf("CFG role=%s sim_echo=%d gain=%d usb_stream=%d\n",
           is_ap ? "AP" : "STA", SIM_ECHO, GAIN_SHIFT, USB_STREAM);
    if (cyw43_arch_init()) return 1;

    if (is_ap) {
        cyw43_arch_enable_ap_mode(WIFI_SSID, WIFI_PASS, CYW43_AUTH_WPA2_AES_PSK);
        ip4_addr_t gw, mask;
        ipaddr_aton(AP_ADDR, &gw);
        IP4_ADDR(&mask, 255, 255, 255, 0);
        dhcp_server_init(&dhcp, &gw, &mask);
    } else {
        cyw43_arch_enable_sta_mode();
        station_join();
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

    uint32_t last_hello = 0;
    uint32_t seen = 0, mic_missed = 0, aec_drop = 0;
#if !USB_STREAM
    uint32_t last_print = time_us_32(), aec_max = 0;
    int32_t in_peak = 0, out_peak = 0;
#endif
#if SIM_ECHO
    int16_t echo_dly[16] = {0};
    int echo_idx = 0;
#endif

    while (true) {
        uint32_t now_us = time_us_32();

        // ---- reset peer if link goes silent ----
        if (peer_ip != 0 && (int32_t)(now_us - last_rx_us) > LINK_TIMEOUT_US) {
            printf("LINK DEAD, restarting discovery\n");
            cyw43_arch_lwip_begin();
            peer_ip = 0;
            have_prev = false;
            rxq_rd = rxq_wr;
            cyw43_arch_lwip_end();
            if (!is_ap && cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
                station_join();
            }
            continue;
        }

        // ---- peer discovery ----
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
                if (aec_state != AEC_IDLE) {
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
#if !USB_STREAM
                        int32_t a = v < 0 ? -v : v;
                        if (a > in_peak) in_peak = a;
#endif
                    }
                    aec_job.seq = (uint16_t)n;
                    __dmb();
                    aec_state = AEC_BUSY;
                    multicore_fifo_push_timeout_us(1, 0);
                }
            }
        }

        // ---- TX Step 2: send finished AEC frame over UDP + USB ----
        if (aec_state == AEC_DONE) {
            __dmb();
#if !USB_STREAM
            if (aec_job.aec_us > aec_max) aec_max = aec_job.aec_us;
            for (int i = 0; i < FRAME_SAMPLES; i++) {
                int32_t a = aec_job.out[i] < 0 ? -aec_job.out[i] : aec_job.out[i];
                if (a > out_peak) out_peak = a;
            }
#endif
            if (peer_ip != 0) {
                uint8_t pkt[PKT_BYTES];
                memcpy(pkt, &aec_job.seq, sizeof(aec_job.seq));
                memcpy(pkt + sizeof(aec_job.seq), aec_job.out, FRAME_SAMPLES * sizeof(int16_t));

                ip_addr_t dst;
                ip_addr_set_ip4_u32(&dst, peer_ip);
                cyw43_arch_lwip_begin();
                struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PKT_BYTES, PBUF_RAM);
                if (p) {
                    memcpy(p->payload, pkt, PKT_BYTES);
                    udp_sendto(pcb, p, &dst, UDP_PORT);
                    pbuf_free(p);
                }
                cyw43_arch_lwip_end();
            }
#if USB_STREAM
            if (tud_cdc_connected() && tud_cdc_write_available() >= sizeof(vis_pkt_t)) {
                static vis_pkt_t vp;
                vp.magic   = 0x55AA55AAu;
                vp.aec_us  = (uint16_t)aec_job.aec_us;
                vp.lost    = (uint16_t)lost;
                vp.micmiss = (uint16_t)mic_missed;
                vp.ring    = (uint16_t)(ring_wr - ring_rd);
                memcpy(vp.far_ref, aec_job.far_ref, sizeof(vp.far_ref));
                memcpy(vp.near,    aec_job.near,    sizeof(vp.near));
                memcpy(vp.out,     aec_job.out,     sizeof(vp.out));
                tud_cdc_write(&vp, sizeof(vp));
                tud_cdc_write_flush();
            }
#endif
            __dmb();
            aec_state = AEC_IDLE;
        }

#if !USB_STREAM
        // ---- 1 Hz heartbeat ----
        if (now_us - last_print >= 1000000u) {
            last_print = now_us;
            printf("S rx=%lu lost=%lu ring=%lu micmiss=%lu aecdrop=%lu in=%ld out=%ld aec=%lu\n",
                   (unsigned long)rx_data, (unsigned long)lost,
                   (unsigned long)(ring_wr - ring_rd), (unsigned long)mic_missed,
                   (unsigned long)aec_drop, (long)in_peak, (long)out_peak,
                   (unsigned long)aec_max);
            in_peak = 0; out_peak = 0; aec_max = 0;
        }
#endif
    }
}
