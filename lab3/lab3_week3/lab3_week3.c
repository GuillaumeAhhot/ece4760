/**
 * ECE 4760 Lab 3: beam angle estimation and PID motor control
 * Based on V. Hunter Adams' MPU6050 VGA demo.
 *
 * Top plot: accelerometer (white), gyro (red), complementary (green).
 * Bottom plot: raw command (red), filtered command (green).
 *
 * Commands: kp|ki|kd|sp <value>, on, off
 * kd uses direct units: D = -kd * angular rate.
 *
 * Hold button: motor off.
 * Release: 0 deg, +30 deg at 5 s, -30 deg at 10 s, 0 deg at 15 s.
 * After the sequence, the controller keeps holding horizontal.
 *
 * Pins: VGA 16-21, MPU6050 SDA 8 / SCL 9, motor PWM 4,
 *       button 11 to GND.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/stdio_usb.h"

#include "hardware/pwm.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "VGA/vga16_graphics_v3.h"
#include "mpu6050.h"
#include "pt_cornell_rp2040_v1_4.h"

// Plot layout
#define LEFT_EDGE 81
#define TOP_PLOT_TOP 80
#define TOP_PLOT_BOTTOM 230
#define BOTTOM_PLOT_TOP 280
#define BOTTOM_PLOT_BOTTOM 430
#define PLOT_WIDTH 530
#define PLOT_DECIMATION 40

// Approximately 1 kHz PWM and control update rate
#define WRAPVAL 6000
#define CLKDIV 25.0f
#define MOTOR_PIN 4
#define MOTOR_CHAN PWM_CHAN_A

// Beam rotation about the IMU y axis
#define ACC_NUM 0
#define ACC_DEN 2
#define GYRO_AXIS 1
#define GYRO_SIGN -1
#define CTRL_SIGN 1

// Estimator and display filters
#define GYRO_W zeropt99
#define ACC_W zeropt01
#define LP_ALPHA zeropt1
#define CMD_SHIFT 6

// Fixed-point arithmetic uses 16 fractional bits
#define DUTY_MAX ((long long)WRAPVAL << 16)
#define INT_LIMIT ((long long)100000 << 16)

#define ANGLE_LOW_ABORT -120.0f
#define ANGLE_HIGH_ABORT 200.0f
#define MANUAL_SP_LIMIT 200.0f

#define BUTTON_PIN 11
#define SEQ_STEP_MS 5000u

enum {
    SEQ_IDLE,
    SEQ_HELD,
    SEQ_RUNNING,
    SEQ_DONE
};

uint slice_num;

fix15 acceleration[3], gyro[3];
fix15 ax_f = 0, az_f = 0;
volatile fix15 accel_angle = 0;
volatile fix15 gyro_angle = 0;
volatile fix15 comp_angle = 0;

volatile fix15 kp = 0;
volatile fix15 ki = 0;
volatile fix15 kd = 0;
volatile fix15 setpoint = 0;
volatile int ctrl_on = 0;

long long integral = 0;
volatile fix15 motor_cmd_raw = 0;
fix15 cmd_lp1 = 0;
volatile fix15 motor_cmd_lp = 0;

volatile int seq_state = SEQ_IDLE;
volatile int seq_step = 0;
volatile uint32_t seq_ms = 0;

volatile fix15 buf_acc[PLOT_WIDTH];
volatile fix15 buf_gyro[PLOT_WIDTH];
volatile fix15 buf_comp[PLOT_WIDTH];
volatile fix15 buf_cmd[PLOT_WIDTH];
volatile fix15 buf_cmd_raw[PLOT_WIDTH];

volatile int head = 0;
int throttle = 0;

// Convert the accelerometer axes to degrees.
static inline fix15 accel_to_angle(fix15 num, fix15 den) {
    return float2fix15(
        atan2f(-fix2float15(num), fix2float15(den)) * 57.29578f
    );
}

// Keep gain products in 64 bits.
static inline long long mul64(fix15 a, fix15 b) {
    return ((long long)a * (long long)b) >> 16;
}

// Stop immediately and cancel the sequence.
static void stop_motor(void) {
    uint32_t irq = save_and_disable_interrupts();

    ctrl_on = 0;
    seq_state = SEQ_IDLE;
    integral = 0;
    motor_cmd_raw = 0;
    pwm_set_chan_level(slice_num, MOTOR_CHAN, 0);

    restore_interrupts(irq);
}

// Start only when the button is released and the angle is within bounds.
static bool enable_motor(void) {
    uint32_t irq = save_and_disable_interrupts();
    float angle = fix2float15(comp_angle);

    bool allowed = gpio_get(BUTTON_PIN)
                && angle > ANGLE_LOW_ABORT
                && angle < ANGLE_HIGH_ABORT;

    if (allowed) ctrl_on = 1;

    restore_interrupts(irq);
    return allowed;
}

// Return the target for each part of the button sequence.
static fix15 sequence_target(int step) {
    if (step == 1) return float2fix15(30.0f);
    if (step == 2) return float2fix15(-30.0f);
    return 0;
}

// Map a value into a 150-pixel plot.
static int plot_y(int bottom, float value, float low, float span) {
    int y = bottom - (int)(150.0f * (value - low) / span);

    if (y < bottom - 150) y = bottom - 150;
    if (y > bottom) y = bottom;

    return y;
}

// Connect adjacent samples of the main traces.
static void draw_seg(int x, int y0, int y1, int color) {
    int top = y0 < y1 ? y0 : y1;
    drawVLine(x, top, abs(y1 - y0) + 1, color);
}

// Place a text label on the VGA display.
static void label(int x, int y, int color, const char *text) {
    setTextColor(color);
    setCursor(x, y);
    writeString((char *)text);
}

// Draw plot scales and live controller status.
static void drawAxes(void) {
    char text[120];
    setTextSize(1);

    drawVLine(80, TOP_PLOT_TOP, 150, CYAN);
    drawHLine(75, TOP_PLOT_TOP, 5, CYAN);
    drawHLine(75, 155, 5, CYAN);
    drawHLine(75, TOP_PLOT_BOTTOM, 5, CYAN);

    label(35, 75, WHITE, "+180");
    label(55, 150, WHITE, "0");
    label(35, 225, WHITE, "-180");
    label(415, 60, WHITE, "ACCEL LP");
    label(490, 60, RED, "GYRO");
    label(535, 60, GREEN, "COMP");

    drawVLine(80, BOTTOM_PLOT_TOP, 150, CYAN);
    drawHLine(75, BOTTOM_PLOT_TOP, 5, CYAN);
    drawHLine(75, 355, 5, CYAN);
    drawHLine(75, BOTTOM_PLOT_BOTTOM, 5, CYAN);

    label(35, 275, WHITE, "6000");
    label(35, 350, WHITE, "3000");
    label(55, 425, WHITE, "0");
    label(LEFT_EDGE, 265, WHITE, "Motor command");
    label(440, 265, RED, "RAW");
    label(475, 265, GREEN, "LOW-PASS");

    snprintf(text, sizeof(text),
             "kp %.1f ki %.4f kd %.2f sp %.1f [%s]",
             fix2float15(kp), fix2float15(ki), fix2float15(kd),
             fix2float15(setpoint), ctrl_on ? "ON" : "OFF");
    label(LEFT_EDGE, 10, WHITE, text);

    snprintf(text, sizeof(text), "angle %.1f raw %.0f lp %.0f",
             fix2float15(comp_angle), fix2float15(motor_cmd_raw),
             fix2float15(motor_cmd_lp));
    label(LEFT_EDGE, 25, WHITE, text);

    if (seq_state == SEQ_HELD) {
        snprintf(text, sizeof(text), "SEQ: button held, motor off");
    } else if (seq_state == SEQ_RUNNING) {
        snprintf(text, sizeof(text), "SEQ: step %d of 4, t=%.1f s",
                 seq_step + 1, seq_ms / 1000.0f);
    } else if (seq_state == SEQ_DONE) {
        snprintf(text, sizeof(text), "SEQ: done, holding horizontal");
    } else {
        snprintf(text, sizeof(text), "SEQ: hold button, then release");
    }

    label(LEFT_EDGE, 40, WHITE, text);
}

// Read the IMU, update the estimator and PID, and store plot samples.
void on_pwm_wrap(void) {
    pwm_clear_irq(slice_num);

    if (!gpio_get(BUTTON_PIN)) {
        ctrl_on = 0;
        pwm_set_chan_level(slice_num, MOTOR_CHAN, 0);
    }

    mpu6050_read_raw(acceleration, gyro);

    ax_f += multfix15(LP_ALPHA, acceleration[ACC_NUM] - ax_f);
    az_f += multfix15(LP_ALPHA, acceleration[ACC_DEN] - az_f);
    accel_angle = accel_to_angle(ax_f, az_f);

    fix15 gyro_delta = multfix15(gyro[GYRO_AXIS], zeropt001);
    fix15 comp_prev = comp_angle;

    if (GYRO_SIGN > 0) {
        gyro_angle -= gyro_delta;
        comp_prev -= gyro_delta;
    } else {
        gyro_angle += gyro_delta;
        comp_prev += gyro_delta;
    }

    comp_angle = multfix15(comp_prev, GYRO_W)
               + multfix15(accel_angle, ACC_W);

    fix15 angle_rate = GYRO_SIGN > 0
                     ? -gyro[GYRO_AXIS] : gyro[GYRO_AXIS];

    float angle = fix2float15(comp_angle);

    if (ctrl_on &&
        (angle <= ANGLE_LOW_ABORT || angle >= ANGLE_HIGH_ABORT)) {
        ctrl_on = 0;
        seq_state = SEQ_IDLE;
    }

    if (ctrl_on) {
        fix15 error = setpoint - comp_angle;
        fix15 rate = angle_rate;

        if (CTRL_SIGN < 0) {
            error = -error;
            rate = -rate;
        }

        long long p = mul64(kp, error);
        long long i = ((long long)ki * integral) >> 16;
        long long d = -mul64(kd, rate);
        long long out = p + i + d;

        // Hold the integral when it would drive the output further into saturation.
        if (!((out > DUTY_MAX && error > 0) ||
              (out < 0 && error < 0))) {
            integral += error;

            if (integral > INT_LIMIT) integral = INT_LIMIT;
            if (integral < -INT_LIMIT) integral = -INT_LIMIT;
        }

        if (ki == 0) integral = 0;

        if (out > DUTY_MAX) out = DUTY_MAX;
        if (out < 0) out = 0;

        motor_cmd_raw = (fix15)out;
        pwm_set_chan_level(slice_num, MOTOR_CHAN, (uint16_t)(out >> 16));
    } else {
        integral = 0;
        motor_cmd_raw = 0;
        pwm_set_chan_level(slice_num, MOTOR_CHAN, 0);
    }

    // Two display-only low-pass stages, about 64 ms per stage.
    cmd_lp1 += (motor_cmd_raw - cmd_lp1) >> CMD_SHIFT;
    motor_cmd_lp += (cmd_lp1 - motor_cmd_lp) >> CMD_SHIFT;

    // About 21 seconds of history across the screen.
    throttle++;
    if (throttle >= PLOT_DECIMATION) {
        throttle = 0;

        buf_acc[head] = accel_angle;
        buf_gyro[head] = gyro_angle;
        buf_comp[head] = comp_angle;
        buf_cmd[head] = motor_cmd_lp;
        buf_cmd_raw[head] = motor_cmd_raw;

        head = (head + 1) % PLOT_WIDTH;
    }
}

// Core 1: redraw the angle and motor-command plots.
static PT_THREAD(protothread_draw(struct pt *pt)) {
    PT_BEGIN(pt);

    static int start, i;
    static int y, prev_comp, prev_cmd;

    drawAxes();
    copy_buffer_to_other();

    while (1) {
        PT_YIELD_UNTIL(pt, draw_start_signal());

        clearLowFrame(0, BLACK);
        drawAxes();

        start = head;

        for (i = 0; i < PLOT_WIDTH; i++) {
            drawPixel(LEFT_EDGE + i,
                      plot_y(TOP_PLOT_BOTTOM,
                             fix2float15(buf_acc[start]), -180, 360),
                      WHITE);

            drawPixel(LEFT_EDGE + i,
                      plot_y(TOP_PLOT_BOTTOM,
                             fix2float15(buf_gyro[start]), -180, 360),
                      RED);

            y = plot_y(TOP_PLOT_BOTTOM,
                       fix2float15(buf_comp[start]), -180, 360);

            if (i == 0) prev_comp = y;
            draw_seg(LEFT_EDGE + i, prev_comp, y, GREEN);
            prev_comp = y;

            drawPixel(LEFT_EDGE + i,
                      plot_y(BOTTOM_PLOT_BOTTOM,
                             fix2float15(buf_cmd_raw[start]), 0, WRAPVAL),
                      RED);

            y = plot_y(BOTTOM_PLOT_BOTTOM,
                       fix2float15(buf_cmd[start]), 0, WRAPVAL);

            if (i == 0) prev_cmd = y;
            draw_seg(LEFT_EDGE + i, prev_cmd, y, GREEN);
            prev_cmd = y;

            start = (start + 1) % PLOT_WIDTH;
        }
    }

    PT_END(pt);
}

// Core 0: debounce the button and run the timed lab sequence.
static PT_THREAD(protothread_button(struct pt *pt)) {
    PT_BEGIN(pt);

    static int pressed = 0;
    static int disagree = 0;
    static int raw, step;
    static uint32_t start_us;

    while (1) {
        PT_YIELD_usec(10000);
        raw = !gpio_get(BUTTON_PIN);

        if (raw != pressed) {
            disagree++;

            if (disagree >= 3) {
                pressed = raw;
                disagree = 0;

                if (pressed) {
                    stop_motor();
                    seq_state = SEQ_HELD;
                } else if (seq_state == SEQ_HELD) {
                    setpoint = sequence_target(0);
                    seq_step = 0;
                    seq_ms = 0;
                    start_us = time_us_32();

                    if (enable_motor()) {
                        seq_state = SEQ_RUNNING;
                    } else {
                        seq_state = SEQ_IDLE;
                    }
                }
            }
        } else {
            disagree = 0;
        }

        if (seq_state == SEQ_RUNNING) {
            if (!ctrl_on) {
                seq_state = SEQ_IDLE;
                continue;
            }

            seq_ms = (time_us_32() - start_us) / 1000u;
            step = seq_ms / SEQ_STEP_MS;
            if (step > 3) step = 3;

            if (step != seq_step) {
                seq_step = step;
                setpoint = sequence_target(step);
            }

            if (step == 3) seq_state = SEQ_DONE;
        }
    }

    PT_END(pt);
}

// Print status at connection and after each command.
static void print_status(void) {
    printf("kp=%.2f ki=%.5f kd=%.2f sp=%.1f "
           "angle=%.2f raw=%.0f lp=%.0f ctrl=%s\r\n",
           fix2float15(kp), fix2float15(ki), fix2float15(kd),
           fix2float15(setpoint), fix2float15(comp_angle),
           fix2float15(motor_cmd_raw), fix2float15(motor_cmd_lp),
           ctrl_on ? "ON" : "OFF");
}

// Core 0: read serial commands while allowing the button thread to run.
static PT_THREAD(protothread_serial(struct pt *pt)) {
    PT_BEGIN(pt);

    static char line[64], cmd[16];
    static int len, c, n;
    static float value;

    while (!stdio_usb_connected()) {
        PT_YIELD_usec(100000);
    }

    printf("\r\nCommands: kp/ki/kd/sp <value>, on, off\r\n");
    printf("Hold button to stop; release to run 0, +30, -30, 0 deg.\r\n");
    printf("kd uses direct units.\r\n");
    print_status();

    while (1) {
        printf("> ");
        len = 0;

        while (1) {
            c = getchar_timeout_us(0);

            if (c == PICO_ERROR_TIMEOUT) {
                PT_YIELD_usec(1000);
                continue;
            }

            if (c == '\r' || c == '\n') {
                if (len == 0) continue;
                printf("\r\n");
                break;
            }

            if ((c == '\b' || c == 127) && len > 0) {
                len--;
                printf("\b \b");
                continue;
            }

            if (c >= 32 && c < 127 && len < (int)sizeof(line) - 1) {
                line[len++] = (char)c;
                putchar(c);
            }
        }

        line[len] = '\0';
        value = 0;
        n = sscanf(line, "%15s %f", cmd, &value);

        if (n < 1) continue;

        if (!strcmp(cmd, "off")) {
            stop_motor();
        } else if (!strcmp(cmd, "on")) {
            seq_state = SEQ_IDLE;

            if (!enable_motor()) {
                printf("Start blocked: button held or angle outside bounds.\r\n");
            }
        } else if (n == 2 && isfinite(value)) {
            if (!strcmp(cmd, "kp") && value >= 0 && value < 30000) {
                kp = float2fix15(value);
            } else if (!strcmp(cmd, "ki") && value >= 0 && value < 100) {
                ki = float2fix15(value);
            } else if (!strcmp(cmd, "kd") && value >= 0 && value < 30000) {
                kd = float2fix15(value);
            } else if (!strcmp(cmd, "sp")
                       && fabsf(value) <= MANUAL_SP_LIMIT) {
                seq_state = SEQ_IDLE;
                setpoint = float2fix15(value);
            } else {
                printf("Invalid command or value.\r\n");
            }
        } else {
            printf("Unknown command or missing value.\r\n");
        }

        print_status();
    }

    PT_END(pt);
}

// Run VGA drawing on core 1.
void core1_entry(void) {
    pt_add_thread(protothread_draw);
    pt_schedule_start;
}

// Initialize hardware, seed the estimator, and start both schedulers.
int main(void) {
    set_sys_clock_khz(150000, true);
    stdio_init_all();

    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);

    initVGA();

    i2c_init(I2C_CHAN, I2C_BAUD_RATE);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    mpu6050_reset();
    mpu6050_read_raw(acceleration, gyro);

    ax_f = acceleration[ACC_NUM];
    az_f = acceleration[ACC_DEN];
    accel_angle = accel_to_angle(ax_f, az_f);
    gyro_angle = accel_angle;
    comp_angle = accel_angle;

    kp = float2fix15(175.0f);
    ki = float2fix15(0.05f);
    kd = float2fix15(40.0f);

    gpio_set_function(MOTOR_PIN, GPIO_FUNC_PWM);
    slice_num = pwm_gpio_to_slice_num(MOTOR_PIN);

    pwm_set_wrap(slice_num, WRAPVAL);
    pwm_set_clkdiv(slice_num, CLKDIV);
    pwm_set_chan_level(slice_num, PWM_CHAN_A, 0);
    pwm_set_chan_level(slice_num, PWM_CHAN_B, 0);

    pwm_clear_irq(slice_num);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, on_pwm_wrap);
    pwm_set_irq_enabled(slice_num, true);
    irq_set_enabled(PWM_IRQ_WRAP, true);
    pwm_set_mask_enabled(1u << slice_num);

    multicore_reset_core1();
    multicore_launch_core1(core1_entry);

    pt_add_thread(protothread_button);
    pt_add_thread(protothread_serial);
    pt_schedule_start;
}