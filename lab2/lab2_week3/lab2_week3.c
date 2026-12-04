/*
 * Digital Galton Board - RP2350
 * ECE 4760, Lab 2
 * Based on Hunter Adams (vha3@cornell.edu) VGA and DMA demos.
 *
 * Both cores update and draw balls on a 16-row Galton board.
 * A rotary encoder adjusts ball count and bounciness; pressing it
 * switches modes. Fast peg impacts trigger a DMA-driven DAC tone.
 *
 * Execution contexts:
 *   protothread_anim   core 0   input, frame setup, half the balls, readout
 *   protothread_anim1  core 1   remaining balls
 *   encoder_isr        core 0   accumulates encoder steps
 *   VGA DMA / PIO      hardware streams pixels and updates buffer pointers
 *   Audio DMA          hardware sends one sine cycle to the DAC per trigger
 *
 * Connections:
 *   GPIO 16, 17       VGA Hsync, Vsync
 *   GPIO 18, 19       VGA green through 470 and 330 ohm resistors
 *   GPIO 20, 21       VGA blue and red through 330 ohm resistors
 *                     Only GPIO 21 carries pixels; GPIO 18-20 stay low.
 *   GPIO 5, 6, 7      MCP4822 CS, SCK, SDI; VOUTA drives the amplifier
 *   GPIO 4            SPI0 MISO, unconnected
 *   GPIO 27, 28       encoder A and B; COM to GND
 *   GPIO 15           encoder switch to GND
 *   GPIO 2, 3         core 0 and core 1 busy markers
 *   GPIO 25           LED lights when frame computation exceeds 16667 us
 *
 * Resources:
 *   PIO0 state machines 0-2, four VGA DMA channels, two audio DMA channels
 *   DMA timer 0, SPI0, both cores, two semaphores
 *   76.8 kB for framebuffers and 432 kB for 54000 ball records
 *   Ball loop executes from RAM at a 400 MHz system clock
 */

#include "VGA/vga1_graphics.h"

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/divider.h"
#include "pico/multicore.h"
#include "pico/sync.h"

#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"
#include "hardware/structs/qmi.h"

#include "pt_cornell_rp2040_v1_4.h"

// Inline these helpers into the RAM-resident ball loop.
#define HOT static inline __attribute__((always_inline))

/* Fixed-point arithmetic */

// Signed 32-bit values with 15 fractional bits.
typedef int32_t fix15;

#define multfix15(a,b) \
  ((fix15)(((int64_t)(a) * (int64_t)(b)) >> 15))

#define float2fix15(a) ((fix15)((a) * 32768.0))
#define fix2float15(a) ((float)(a) / 32768.0)
#define absfix15(a)    abs(a)
#define int2fix15(a)   ((fix15)((int64_t)(a) * 32768LL))
#define fix2int15(a)   ((int)((a) >> 15))

#define divfix(a,b) \
  ((fix15)div_s64s64((int64_t)(a) * 32768LL, (int64_t)(b)))

/* Drawing */

// Sprite half-widths, listed from top to bottom.
static const int8_t ball_hw[9] = {
  2, 3, 4, 4, 4, 4, 4, 3, 2
};

static const int8_t peg_hw[13] = {
  2, 4, 5, 5, 6, 6, 6, 6, 6, 5, 5, 4, 2
};

// Pixels drawn at each end of a sprite row.
// The top and bottom rows are filled across.
static const int8_t ball_edge[9] = {
  4, 1, 1, 1, 1, 1, 1, 1, 4
};

static const int8_t peg_edge[13] = {
  4, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 4
};

// One mask per row; bit i maps to screen position x - r + i.
static uint32_t ball_rows[9];
static uint32_t peg_rows[13];

// Build sprite masks once, avoiding shape calculations during drawing.
static void buildRows(
  uint32_t *rows, const int8_t *hw, const int8_t *edge, int r)
{
  for (int i = 0; i <= 2 * r; i++) {
    int left = r - hw[i];
    int width = 2 * hw[i];
    int n = edge[i];

    if (2 * n >= width) {
      rows[i] = ((1u << width) - 1) << left;
    } else {
      uint32_t ends = (1u << n) - 1;
      rows[i] = (ends << left) | (ends << (left + width - n));
    }
  }
}

// OR sprite rows into the 1-bit buffer; reject sprites crossing an edge.
HOT void drawSprite(int x, int y, const uint32_t *rows, int r)
{
  if (y < r || y > 479 - r || x < r || x > 639 - r)
    return;

  int sx = x - r;
  int sh = sx & 7;
  uint8_t *p = (uint8_t *)current_draw_buffer
               + VGA_ROW_BYTES * (y - r) + (sx >> 3);

  for (int i = 0; i <= 2 * r; i++, p += VGA_ROW_BYTES) {
    uint32_t m = rows[i] << sh;

    p[0] |= (uint8_t)m;
    p[1] |= (uint8_t)(m >> 8);

    // A shifted peg row can span three bytes; a ball row needs two.
    if (r > 4)
      p[2] |= (uint8_t)(m >> 16);
  }
}

// Set pixels [x, x + w) in one row; the caller supplies valid bounds.
static inline void hspan(uint8_t *row, int x, int w)
{
  int x1 = x + w - 1;
  int b0 = x >> 3;
  int b1 = x1 >> 3;
  uint8_t m0 = (uint8_t)(0xFF << (x & 7));
  uint8_t m1 = (uint8_t)(0xFF >> (7 - (x1 & 7)));

  if (b0 == b1) {
    row[b0] |= m0 & m1;
    return;
  }

  row[b0] |= m0;

  for (int b = b0 + 1; b < b1; b++)
    row[b] = 0xFF;

  row[b1] |= m1;
}

// Draw a rectangle outline using byte spans and individual edge bits.
static inline void drawRectOutlineFast(int x, int y, int w, int h)
{
  if (w <= 0 || h <= 0 ||
      x < 0 || y < 0 || x + w > 640 || y + h > 480)
    return;

  uint8_t *row = (uint8_t *)current_draw_buffer + VGA_ROW_BYTES * y;
  int lb = x >> 3;
  int rb = (x + w - 1) >> 3;
  uint8_t lm = (uint8_t)(1u << (x & 7));
  uint8_t rm = (uint8_t)(1u << ((x + w - 1) & 7));

  hspan(row, x, w);

  for (int i = 1; i < h - 1; i++) {
    row += VGA_ROW_BYTES;
    row[lb] |= lm;
    row[rb] |= rm;
  }

  if (h > 1)
    hspan(row + VGA_ROW_BYTES, x, w);
}

/* Audio */

#define sine_table_size 256
#define DAC_config_chan_A 0b0011000000000000

#define PIN_MISO 4
#define PIN_CS   5
#define PIN_SCK  6
#define PIN_MOSI 7
#define SPI_PORT spi0

int raw_sin[sine_table_size];
unsigned short DAC_data[sine_table_size];
unsigned short *address_pointer = &DAC_data[0];

int data_chan;
int ctrl_chan;

// Build one sine cycle and configure DMA to play it once per trigger.
void init_audio_dma()
{
  spi_init(SPI_PORT, 20000000);
  spi_set_format(SPI_PORT, 16, 0, 0, 0);

  gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
  gpio_set_function(PIN_CS, GPIO_FUNC_SPI);
  gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
  gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);

  // Each table entry includes the channel A DAC command bits.
  for (int i = 0; i < sine_table_size; i++) {
    raw_sin[i] = (int)(
      2047 * sin((float)i * 6.283 / (float)sine_table_size) + 2047
    );

    DAC_data[i] = DAC_config_chan_A | (raw_sin[i] & 0x0fff);
  }

  data_chan = dma_claim_unused_channel(true);
  ctrl_chan = dma_claim_unused_channel(true);

  // Rewind the data channel before starting playback.
  dma_channel_config c = dma_channel_get_default_config(ctrl_chan);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
  channel_config_set_read_increment(&c, false);
  channel_config_set_write_increment(&c, false);
  channel_config_set_chain_to(&c, data_chan);

  dma_channel_configure(
    ctrl_chan,
    &c,
    &dma_hw->ch[data_chan].read_addr,
    &address_pointer,
    1,
    false
  );

  dma_channel_config c2 = dma_channel_get_default_config(data_chan);
  channel_config_set_transfer_data_size(&c2, DMA_SIZE_16);
  channel_config_set_read_increment(&c2, true);
  channel_config_set_write_increment(&c2, false);

  // Timer 0 requests samples at about 67.1 kHz with a 400 MHz clock.
  dma_timer_set_fraction(0, 0x000B, 0xffff);
  channel_config_set_dreq(&c2, 0x3b);

  // No chain back: playback stops after the 256 samples.
  dma_channel_configure(
    data_chan,
    &c2,
    &spi_get_hw(SPI_PORT)->dr,
    DAC_data,
    sine_table_size,
    false
  );
}

// Start the control DMA channel to request a collision tone.
static inline void play_thunk()
{
  dma_channel_start(ctrl_chan);
}

/* Board geometry */

#define NUM_ROWS     16
#define PEG_TOP_Y    40
#define PEG_X0       320
#define PEG_DX       38
#define PEG_DY       19
#define PEG_RADIUS   6
#define BALL_RADIUS  4

// Record balls below the last row's contact zone, at y > 335.
#define EXIT_Y \
  (PEG_TOP_Y + (NUM_ROWS - 1) * PEG_DY + PEG_RADIUS + BALL_RADIUS)

#define MAX_BALLS       54000
#define START_BALLS     54000
#define SPAWN_PER_FRAME 100

// Positive values shift the split toward core 1 by about half this amount.
// Use GPIO 2 and 3 to compare the cores' workloads.
#define CORE1_EXTRA     0

fix15 GRAVITY = float2fix15(0.37);
fix15 BOUNCINESS = float2fix15(0.4);
fix15 COLLIDE_DIST;

/* User interface */

#define ENC_A      27
#define ENC_B      28
#define ENC_SW     15
#define LED_PIN    25
#define CORE0_GPIO 2
#define CORE1_GPIO 3

#define BALL_STEP   10
#define BOUNCE_STEP float2fix15(0.05)

enum {
  MODE_BALLS,
  MODE_BOUNCE,
  NUM_MODES
};

int mode = MODE_BALLS;
int target_balls = START_BALLS;

// The ISR accumulates steps; core 0 consumes them once per frame.
volatile int encoder_delta = 0;

// Read direction from B on each falling edge of A.
void encoder_isr(uint gpio, uint32_t events)
{
  if (gpio_get(ENC_B))
    encoder_delta++;
  else
    encoder_delta--;
}

/* Histogram */

#define NUM_BINS     (NUM_ROWS + 1)
#define BOTTOM_PEG_X (PEG_X0 - (NUM_ROWS - 1) * (PEG_DX / 2))
#define HIST_TEXT_Y  340
#define HIST_TOP     350
#define HIST_BOTTOM  480
#define HIST_H       (HIST_BOTTOM - HIST_TOP)
#define BAR_W        32

// Separate counters let each core record exits without a shared increment.
int hist[2][NUM_BINS];
int fallen[2];

// Cache the count labels between refreshes.
static uint8_t hist_text_pixels[VGA_ROW_BYTES * (HIST_TOP - HIST_TEXT_Y)];
static uint32_t hist_text_updated = 0;
static bool hist_text_dirty = true;

// Clear both cores' counts while core 1 is idle.
void resetHistogram()
{
  memset(hist, 0, sizeof(hist));
  fallen[0] = fallen[1] = 0;
  hist_text_dirty = true;
}

// Count an exit in its 38-pixel bin; outer bins collect the tails.
static inline void recordBin(fix15 x, int core)
{
  int px = fix2int15(x);
  int bin;

  if (px < BOTTOM_PEG_X) {
    bin = 0;
  } else {
    bin = (px - BOTTOM_PEG_X) / PEG_DX + 1;

    if (bin > NUM_BINS - 1)
      bin = NUM_BINS - 1;
  }

  hist[core][bin]++;
  fallen[core]++;
}

// Combine counts and draw bars; refresh labels once per second or after reset.
void drawHistogram()
{
  char cnt[12];
  int sum[NUM_BINS];
  int maxv = 0;

  for (int b = 0; b < NUM_BINS; b++) {
    sum[b] = hist[0][b] + hist[1][b];

    if (sum[b] > maxv)
      maxv = sum[b];
  }

  uint32_t now = time_us_32();
  char *text_area = current_draw_buffer + VGA_ROW_BYTES * HIST_TEXT_Y;

  if (hist_text_dirty ||
      (uint32_t)(now - hist_text_updated) >= 1000000u) {
    // Render and save the updated label strip.
    memset(text_area, 0, sizeof(hist_text_pixels));

    for (int b = 0; b < NUM_BINS; b++) {
      snprintf(cnt, sizeof(cnt), "%d", sum[b]);

      drawTextAscii(
        b * PEG_DX + 2, HIST_TEXT_Y, cnt, WHITE, BLACK
      );
    }

    memcpy(hist_text_pixels, text_area, sizeof(hist_text_pixels));

    hist_text_updated = now;
    hist_text_dirty = false;
  } else {
    // Restore labels erased by the frame clear.
    memcpy(text_area, hist_text_pixels, sizeof(hist_text_pixels));
  }

  if (maxv == 0)
    return;

  // Scale the tallest bar to the full histogram height.
  for (int b = 0; b < NUM_BINS; b++) {
    int h = (int)((int64_t)sum[b] * HIST_H / maxv);

    if (h > 0)
      drawRectOutlineFast(b * PEG_DX, HIST_BOTTOM - h, BAR_W, h);
  }
}

/* Balls */

// Store each ball in eight bytes; widen to fix15 for physics.
typedef struct {
  int16_t x, y;     // 1/32 pixel; range -1024 to just below 1024.
  int16_t vx, vy;   // 1/512 pixel/frame; range -64 to just below 64.
} ball_t;

typedef struct {
  fix15 x, y, vx, vy;
} ball_state_t;

#define POS_LOAD(p)  ((fix15)(p) * 1024)
#define VEL_LOAD(v)  ((fix15)(v) * 64)

// Round to nearest when storing initial values.
#define POS_STORE(p) ((int16_t)(((p) + (1 << 9)) >> 10))
#define VEL_STORE(v) ((int16_t)(((v) + (1 << 5)) >> 6))

#define POS_TO_PX(p) ((p) >> 5)

// Live balls occupy [0, active_count).
ball_t balls[MAX_BALLS];
int active_count = 0;

static uint32_t rng_state[2] = {
  0x12345678,
  0x9E3779B9
};

// Advance this core's xorshift32 generator.
static inline uint32_t rng(int core)
{
  uint32_t x = rng_state[core];

  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;

  return rng_state[core] = x;
}

// Spawn at (320, 0), with zero vertical speed and vx near +/-0.25.
void spawnBall(int i, int core)
{
  ball_t *b = &balls[i];
  int32_t launch = (int32_t)(rng(core) & 0xffffu) - 32768;

  b->x = POS_STORE(int2fix15(PEG_X0));
  b->y = 0;
  b->vx = VEL_STORE(launch >> 2);
  b->vy = 0;
}

// Draw all 136 pegs from the precomputed outline masks.
void drawPegs()
{
  for (int r = 0; r < NUM_ROWS; r++) {
    int row_x0 = PEG_X0 - r * (PEG_DX / 2);
    int row_y = PEG_TOP_Y + r * PEG_DY;

    for (int k = 0; k <= r; k++)
      drawSprite(row_x0 + k * PEG_DX, row_y, peg_rows, PEG_RADIUS);
  }
}

// intermediate_term is twice the approach speed along the estimated normal.
// This sets the sound and damping threshold near 1 pixel/frame.
#define IMPACT_MIN int2fix15(2)

// Push out an overlapping ball; reflect inward motion and damp fast impacts.
HOT void collidePeg(ball_state_t *s, int r, int k)
{
  fix15 peg_x = int2fix15(
    PEG_X0 - r * (PEG_DX / 2) + k * PEG_DX
  );
  fix15 peg_y = int2fix15(PEG_TOP_Y + r * PEG_DY);

  fix15 dx = s->x - peg_x;
  fix15 dy = s->y - peg_y;

  fix15 ax = absfix15(dx);
  fix15 ay = absfix15(dy);

  // Reject points outside the contact bounding box.
  if (ax >= COLLIDE_DIST || ay >= COLLIDE_DIST)
    return;

  fix15 largest = (ax > ay) ? ax : ay;
  fix15 smallest = (ax > ay) ? ay : ax;

  // Estimate distance with alpha = 123/128 and beta = 51/128.
  fix15 distance = (123 * largest + 51 * smallest) >> 7;

  if (distance == 0 || distance >= COLLIDE_DIST)
    return;

  // Compute one reciprocal for both normal components.
  uint32_t inv_distance = (1u << 30) / (uint32_t)distance;

  // Form unsigned component magnitudes, then restore their signs.
  // The estimated distance makes this normal only approximately unit length.
  fix15 normal_x = (fix15)(
    ((uint32_t)ax * inv_distance) >> 15
  );
  fix15 normal_y = (fix15)(
    ((uint32_t)ay * inv_distance) >> 15
  );

  if (dx < 0)
    normal_x = -normal_x;

  if (dy < 0)
    normal_y = -normal_y;

  fix15 intermediate_term = -2 * (
    multfix15(normal_x, s->vx) +
    multfix15(normal_y, s->vy)
  );

  // Use a nominal 11-pixel separation along the estimated normal.
  s->x = peg_x + normal_x * (PEG_RADIUS + BALL_RADIUS + 1);
  s->y = peg_y + normal_y * (PEG_RADIUS + BALL_RADIUS + 1);

  // Reflect only if the ball is moving into the peg.
  if (intermediate_term > 0) {
      s->vx += multfix15(normal_x, intermediate_term);
      s->vy += multfix15(normal_y, intermediate_term);

      // Slow contacts reflect without damping or sound.
      if (intermediate_term > IMPACT_MIN) {
        play_thunk();

        s->vx = multfix15(BOUNCINESS, s->vx);
        s->vy = multfix15(BOUNCINESS, s->vy);
      }
    }
}

// Advance one frame: 0 = active, 1 = board exit, 2 = screen escape.
HOT int updateBall(ball_state_t *s)
{
  // Check for a recorded exit before advancing the position.
  if (s->y > int2fix15(EXIT_Y))
    return 1;

  s->x += s->vx;
  s->y += s->vy;

  // Screen escapes are respawned without a histogram entry.
  if (s->x < 0 || s->x > int2fix15(639) ||
      s->y < 0 || s->y > int2fix15(479))
    return 2;

  // Test one candidate peg using rounded row and column indices.
  // A narrow band near a row boundary can select the wrong row,
  // delaying or missing contact.
  int px = fix2int15(s->x);
  int py = fix2int15(s->y);
  int r = (py - PEG_TOP_Y + PEG_DY / 2) / PEG_DY;

  if (r >= 0 && r < NUM_ROWS) {
    int rel = px - (PEG_X0 - r * (PEG_DX / 2)) + PEG_DX / 2;

    if (rel >= 0) {
      int k = rel / PEG_DX;

      if (k <= r)
        collidePeg(s, r, k);
    }
  }

  // Apply gravity after collision handling.
  s->vy += GRAVITY;

  return 0;
}

// Poll the mode button and apply encoder steps, resetting counts on changes.
void handleInput()
{
  static bool sw_prev = true;
  bool sw = gpio_get(ENC_SW);

  if (sw_prev && !sw)
    mode = (mode + 1) % NUM_MODES;

  sw_prev = sw;

  // Read and clear together so an interrupt cannot lose a step between them.
  uint32_t irq = save_and_disable_interrupts();
  int d = encoder_delta;
  encoder_delta = 0;
  restore_interrupts(irq);

  if (d == 0)
    return;

  bool changed = false;

  if (mode == MODE_BALLS) {
    int n = target_balls + d * BALL_STEP;

    if (n < 0)
      n = 0;

    if (n > MAX_BALLS)
      n = MAX_BALLS;

    changed = (n != target_balls);
    target_balls = n;
  } else if (mode == MODE_BOUNCE) {
    fix15 v = BOUNCINESS + d * BOUNCE_STEP;

    if (v < 0)
      v = 0;

    if (v > int2fix15(1))
      v = int2fix15(1);

    changed = (v != BOUNCINESS);
    BOUNCINESS = v;
  }

  if (changed)
    resetHistogram();
}

// Update, store and draw this core's ball range; execute the loop from RAM.
static void __not_in_flash_func(processBalls)(int start, int end, int core)
{
  for (int i = start; i < end; i++) {
    ball_t *b = &balls[i];

    ball_state_t s = {
      POS_LOAD(b->x), POS_LOAD(b->y),
      VEL_LOAD(b->vx), VEL_LOAD(b->vy)
    };

    int result = updateBall(&s);

    if (result != 0) {
      if (result == 1)
        recordBin(s.x, core);

      // Respawned balls are first drawn on their next update.
      spawnBall(i, core);
      continue;
    } else {
      uint32_t r = rng(core);

      // Add random offsets before dropping fractional bits.
      // One draw supplies all four rounding offsets.
      b->x = (int16_t)(
        (s.x + (fix15)(r & 1023u)) >> 10
      );
      b->y = (int16_t)(
        (s.y + (fix15)((r >> 10) & 1023u)) >> 10
      );
      b->vx = (int16_t)(
        (s.vx + (fix15)((r >> 20) & 63u)) >> 6
      );
      b->vy = (int16_t)(
        (s.vy + (fix15)((r >> 26) & 63u)) >> 6
      );

      // Give zero horizontal velocity a small kick to break center lockups.
      if (b->vx == 0)
        b->vx = (r & 1u) ? 1 : -1;
    }

    drawSprite(POS_TO_PX(b->x), POS_TO_PX(b->y), ball_rows, BALL_RADIUS);
  }
}

/* Multicore animation */

semaphore_t sem_start, sem_done;
volatile int core1_start, core1_end;

// Wait for an assigned range, process it, then signal completion.
// GPIO 3 marks the time spent processing balls.
static PT_THREAD(protothread_anim1(struct pt *pt))
{
  PT_BEGIN(pt);

  while (1) {
    PT_SEM_SDK_WAIT(pt, &sem_start);

    gpio_put(CORE1_GPIO, 1);
    processBalls(core1_start, core1_end, 1);
    gpio_put(CORE1_GPIO, 0);

    PT_SEM_SDK_SIGNAL(pt, &sem_done);
  }

  PT_END(pt);
}

// Register and run the worker thread on core 1.
void core1_main()
{
  pt_add_thread(protothread_anim1);
  pt_schedule_start;
}

// Prepare the frame, split ball work, then draw the readout after both finish.
// GPIO 2 is low while waiting for a frame signal or core 1.
static PT_THREAD(protothread_anim(struct pt *pt))
{
  PT_BEGIN(pt);

  // Static storage preserves values across protothread yields.
  static char buf[40];
  static uint32_t frame_us = 0;
  static uint32_t t_start;

  while (1) {
    PT_YIELD_UNTIL(pt, draw_start_signal());

    t_start = time_us_32();
    gpio_put(CORE0_GPIO, 1);

    handleInput();

    clearLowFrame(0, BLACK);
    drawPegs();
    drawHistogram();

    // Drop excess balls immediately; add at most 100 per frame.
    if (active_count > target_balls)
      active_count = target_balls;

    for (int s = 0;
         s < SPAWN_PER_FRAME && active_count < target_balls;
         s++) {
      spawnBall(active_count, 0);
      active_count++;
    }

    // Core 0 takes [0, split); core 1 takes [split, active_count).
    int split = (active_count - CORE1_EXTRA) / 2;

    if (split < 0)
      split = 0;

    core1_start = split;
    core1_end = active_count;

    PT_SEM_SDK_SIGNAL(pt, &sem_start);

    processBalls(0, split, 0);

    gpio_put(CORE0_GPIO, 0);
    PT_SEM_SDK_WAIT(pt, &sem_done);
    gpio_put(CORE0_GPIO, 1);

    // Both cores are done with the balls and counters before the readout.
    sprintf(buf, "Balls: %d", target_balls);
    drawTextAscii(20, 10, buf, WHITE, BLACK);

    sprintf(buf, "Bounciness: %.2f", fix2float15(BOUNCINESS));
    drawTextAscii(20, 20, buf, WHITE, BLACK);

    sprintf(buf, "Fallen: %d", fallen[0] + fallen[1]);
    drawTextAscii(20, 30, buf, WHITE, BLACK);

    sprintf(
      buf, "Time: %lu s",
      (unsigned long)(to_ms_since_boot(get_absolute_time()) / 1000)
    );
    drawTextAscii(20, 40, buf, WHITE, BLACK);

    sprintf(
      buf, "Mode: %s",
      (mode == MODE_BALLS) ? "BALLS" : "BOUNCINESS"
    );
    drawTextAscii(20, 50, buf, WHITE, BLACK);

    // Display the previous frame's compute time.
    sprintf(buf, "Frame: %lu us", (unsigned long)frame_us);
    drawTextAscii(20, 60, buf, WHITE, BLACK);

    // Measure elapsed computation, including the wait for core 1.
    frame_us = time_us_32() - t_start;
    gpio_put(LED_PIN, frame_us > 16667);
    gpio_put(CORE0_GPIO, 0);
  }

  PT_END(pt);
}

// Change the flash divider from RAM before raising the system clock.
static void __no_inline_not_in_flash_func(set_flash_divider)(uint div)
{
  uint32_t t = qmi_hw->m[0].timing;
  t = (t & ~QMI_M0_TIMING_CLKDIV_BITS) | (div << QMI_M0_TIMING_CLKDIV_LSB);
  qmi_hw->m[0].timing = t;
}

// Configure clocks, peripherals and shared state, then start both cores.
int main()
{
  // Raise core voltage and keep flash at 100 MHz with a 400 MHz clock.
  vreg_set_voltage(VREG_VOLTAGE_1_30);
  sleep_ms(10);
  set_flash_divider(4);
  set_sys_clock_khz(400000, true);
  stdio_init_all();
  initVGA();

  COLLIDE_DIST = int2fix15(PEG_RADIUS + BALL_RADIUS);

  buildRows(ball_rows, ball_hw, ball_edge, BALL_RADIUS);
  buildRows(peg_rows, peg_hw, peg_edge, PEG_RADIUS);

  init_audio_dma();

  // Encoder contacts and switch pull their inputs low when closed.
  gpio_init(ENC_A);
  gpio_set_dir(ENC_A, GPIO_IN);
  gpio_pull_up(ENC_A);

  gpio_init(ENC_B);
  gpio_set_dir(ENC_B, GPIO_IN);
  gpio_pull_up(ENC_B);

  gpio_init(ENC_SW);
  gpio_set_dir(ENC_SW, GPIO_IN);
  gpio_pull_up(ENC_SW);

  // Scope markers and deadline LED start low.
  gpio_init(CORE0_GPIO);
  gpio_set_dir(CORE0_GPIO, GPIO_OUT);
  gpio_put(CORE0_GPIO, 0);

  gpio_init(CORE1_GPIO);
  gpio_set_dir(CORE1_GPIO, GPIO_OUT);
  gpio_put(CORE1_GPIO, 0);

  gpio_init(LED_PIN);
  gpio_set_dir(LED_PIN, GPIO_OUT);
  gpio_put(LED_PIN, 0);

  gpio_set_irq_enabled_with_callback(
    ENC_A,
    GPIO_IRQ_EDGE_FALL,
    true,
    &encoder_isr
  );

  // Start with no pending work or completion signals.
  sem_init(&sem_start, 0, 1);
  sem_init(&sem_done, 0, 1);

  multicore_reset_core1();
  multicore_launch_core1(&core1_main);

  pt_add_thread(protothread_anim);
  pt_schedule_start;
}