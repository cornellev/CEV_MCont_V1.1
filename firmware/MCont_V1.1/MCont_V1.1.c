#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "pico/time.h"
#include "hardware/spi.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/structs/io_bank0.h"
#include "framed_spi.h"

// ====================================================================
//
//     ↓ telemetry code ↓
//    (thank you daniel haniel sorokin)
//
// ====================================================================

// SPI configuration 
#define SPI_PORT spi0
#define PIN_RX   0
#define PIN_CS   1
#define PIN_SCK  2
#define PIN_TX   3

#define PAYLOAD_LEN (4u + 4u + 4u)   // ts_us + motor_rpm + throttle
#define FRAME_MAX_BYTES FRAMED_SPI_FRAME_MAX_BYTES(PAYLOAD_LEN)

uint8_t payload_buf[PAYLOAD_LEN];
uint8_t frame_buf[FRAME_MAX_BYTES];
static framed_spi_t framed;

typedef struct __attribute__((packed)) {
    uint32_t ts_us;
    float motor_rpm;
    float throttle;
} telemetry_t;

volatile telemetry_t latest_telem = {0};

spin_lock_t *telem_lock;

static void build_payload(uint8_t *payload) {
    uint32_t save = spin_lock_blocking(telem_lock);
    telemetry_t snap = latest_telem;
    spin_unlock(telem_lock, save);
    
    framed_spi_pack_u32_le(&payload[0], snap.ts_us);
    framed_spi_pack_f32_le(&payload[4], snap.motor_rpm / 5.0f); // divide by 5 for gearbox
    framed_spi_pack_f32_le(&payload[8], snap.throttle);
}

static void spi_irq_handler(uint gpio, uint32_t events) {
    (void)gpio;

    if (events & GPIO_IRQ_EDGE_RISE) {
        uint32_t now_us = (uint32_t)time_us_64();
        build_payload(payload_buf);
        (void)framed_spi_send_payload(&framed, payload_buf, PAYLOAD_LEN);
    } 
    
    if (events & GPIO_IRQ_EDGE_FALL) {
        framed_spi_end_transaction(&framed);
    }
}

// the rotor position as defined by hall input values. 
// note that this value does not change incrementally as the motor moves!
volatile int state;

void core1_entry() {    
    spi_init(SPI_PORT, 1000 * 1000);
    spi_set_slave(SPI_PORT, true);
    spi_set_format(SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_1, false);

    gpio_set_function(PIN_RX, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_TX, GPIO_FUNC_SPI);

    framed_spi_init(&framed, SPI_PORT, PIN_TX, DREQ_SPI0_TX, frame_buf, FRAME_MAX_BYTES);

    gpio_init(PIN_CS);
    gpio_set_dir(PIN_CS, GPIO_IN);
    gpio_set_irq_enabled_with_callback(
        PIN_CS,
        GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE,
        true,
        &spi_irq_handler
    );

    while (true) {
        tight_loop_contents();
        printf("State: %d\n", state);
    }
}

// ====================================================================
//
//     ↓ motor control code ↓
//    (keeping all the telemetry-related code above this line, 
//     except initialization in main() and updating the telemetry_t struct)
//
// ====================================================================

#define LED 17

#define TAU 1e6 // time constant in us for low-pass filter
const uint32_t timer_us = 100 * 1000; // 100ms update velocity without hall trigger

// controls, velocity feedback, and volts per hertz values
volatile int dir = 1; // Car dir = 1, dyno dir = 1
volatile uint32_t prev_control = 0b000000;
volatile float motor_rpm = 0.0f;
const float MAX_VOLTAGE_AT_STALL = 4.0f;
const float RATED_MOTOR_VOLTAGE = 48.0f;
const float RATED_MOTOR_RPM = 3000.0f;
// const float RATED_MOTOR_VOLTAGE = 31.0f;
// const float RATED_MOTOR_RPM = 31.0f * (3000.0f / 48.0f);
const float MAX_DUTY_AT_STALL = MAX_VOLTAGE_AT_STALL / RATED_MOTOR_VOLTAGE;

#define MIN_RPM 1.0f

// if the motor is stationary, then the interrupt needs to be called
// periodically to avoid the interrupt from never being called
// and the motor_rpm from never being updated
struct repeating_timer timer;

// time of last irq
volatile uint32_t irq_prev_time = 0;

// commutation table. values 0 = MOTA, 1 = MOTB, 2 = MOTC. indicies 0 = PWM, 1 = GND, 2 = floating.
const uint8_t out[2][6][3] = {
    { // clockwise
        {1,2,0},
        {0,1,2},
        {0,2,1},
        {2,0,1},
        {1,0,2},
        {2,1,0},
    },
    { // counterclockwise
        {2,1,0},
        {1,0,2},
        {2,0,1},
        {0,2,1},
        {0,1,2},
        {1,2,0},
    }
};

const uint8_t next[2][6] = { 
    { 4, 2, 0, 5, 3, 1 }, // clockwise
    { 2, 5, 1, 4, 0, 3 }  // counterclockwise
};

// inputs (in the order MOTA, MOTB, MOTC)
#define THROTTLE_ADC 26
const uint pwm_pins[3] = {5, 6, 9};
const uint en_pins[3] = {4, 7, 8};
const uint8_t en_bit[3] = {0, 3, 4};
const uint hall_pins[3] = {18, 19, 20};

#define CLKDIV 50
#define WRAPVAL 1000
uint pwm_slices[3];

#define abs(a) ((a>0) ? a:-a)

float constrainf(float x, float min, float max) {
    if (x < min) { return min; }
    if (x > max) { return max; }
    return x;
}

int adc_deadzone(int adc_value)
{
    const int DEADZONE = 100; // adc units

    if (adc_value < DEADZONE)
        return 0;
    if (adc_value > 4095 - DEADZONE)
        return 4095;
    adc_value = (adc_value - DEADZONE) * 4095 / (4095 - DEADZONE);
    return adc_value;
}

// Update values to drive the phases.
void update_control() {
    int pwm = out[dir][state][0];
    int gnd = out[dir][state][1];
    int tri = out[dir][state][2];    
    
    gpio_put(en_pins[tri], 0);

    gpio_set_function(pwm_pins[tri], GPIO_FUNC_SIO);
    gpio_set_dir(pwm_pins[tri], GPIO_OUT);
    gpio_put(pwm_pins[tri], 0);
    gpio_put(en_pins[tri], 0);

    gpio_set_function(pwm_pins[gnd], GPIO_FUNC_SIO);
    gpio_set_dir(pwm_pins[gnd], GPIO_OUT);
    gpio_put(pwm_pins[gnd], 0);
    gpio_put(en_pins[gnd], 1);

    gpio_set_function(pwm_pins[pwm], GPIO_FUNC_PWM);
    gpio_put(en_pins[pwm], 1);
}

void irq_handler(uint gpio, uint32_t events) {
    // Update rotor position & gate outputs.
    int a = gpio_get(hall_pins[0]);
    int b = gpio_get(hall_pins[1]);
    int c = gpio_get(hall_pins[2]);
    if ((((a << 2) | (b << 1) | (c)) - 1) != next[dir][state]) { return; }
    state = ((a << 2) | (b << 1) | (c)) - 1;
    update_control();

    // Velocity feedback
    int irq_current_time = time_us_32();

    // time between steps in microseconds
    float step_period = (float)(irq_current_time - irq_prev_time);
    if (step_period <= 600.0f) { // invalid period, ignore
        return;
    }

    irq_prev_time = irq_current_time;

    // step/us * 1 elec. rev/6 steps * 1 mech. rev/4 elec. rev * 1e6 us/s * 60 s/min
    // = 2.5e6 rpm
    float raw_rpm = 2.5e6f / step_period; 

    // low-pass filter
    float alpha = step_period / (TAU + step_period);
    motor_rpm = alpha * raw_rpm + (1.0f - alpha) * motor_rpm;
}

int main() {
    // Overclocking, be aware that changing the system clock affects the switching dead time!
    set_sys_clock_khz(250000, true) ;
    stdio_init_all();

    telem_lock = spin_lock_init(spin_lock_claim_unused(true));
    multicore_launch_core1(core1_entry); 
    
    // Status LED
    gpio_init(LED);
    gpio_set_dir(LED, GPIO_OUT);
    gpio_put(LED, 1);
    
    // configure adc for throttle input
    gpio_init(THROTTLE_ADC);
    gpio_set_dir(THROTTLE_ADC, GPIO_IN);
    adc_init();
    adc_gpio_init(THROTTLE_ADC);
    adc_select_input(0);

    // hall effect sensors
    gpio_set_irq_enabled_with_callback(
        hall_pins[0], 
        GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, 
        true, 
        &irq_handler
    );

    for (int i = 0; i < 3; i++)
    {
        gpio_init(hall_pins[i]);
        gpio_set_dir(hall_pins[i], GPIO_IN);
        gpio_pull_up(hall_pins[i]);
        gpio_set_irq_enabled(
            hall_pins[i], 
            GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, 
            true
        );

        gpio_set_function(pwm_pins[i], GPIO_FUNC_PWM);
        pwm_slices[i] = pwm_gpio_to_slice_num(pwm_pins[i]);
        pwm_set_clkdiv_int_frac(pwm_slices[i], CLKDIV, 0);
        pwm_set_wrap(pwm_slices[i], WRAPVAL);
        pwm_set_enabled(pwm_slices[i], true);

        gpio_init(en_pins[i]);
        gpio_set_dir(en_pins[i], GPIO_OUT);
        gpio_put(en_pins[i], 0);
    }  
    int a = gpio_get(hall_pins[0]);
    int b = gpio_get(hall_pins[1]);
    int c = gpio_get(hall_pins[2]);
    state = ((a << 2) | (b << 1) | (c)) - 1;

    while (true)
    {
        
        if (time_us_32() - irq_prev_time > timer_us) {

            // Timeout for hall input jitter filter.
            int a = gpio_get(hall_pins[0]);
            int b = gpio_get(hall_pins[1]);
            int c = gpio_get(hall_pins[2]);
            state = ((a << 2) | (b << 1) | (c)) - 1;
            update_control();

            // no velocity on boot
            if (irq_prev_time == 0) {
                motor_rpm = 0.0f;
            }

            float timer_period = (float)(time_us_32() - irq_prev_time);
            
            // low-pass filter
            float raw_rpm = 2.5e6f / timer_period; 
            float alpha = timer_period / (TAU + timer_period);
            motor_rpm = alpha * raw_rpm + (1.0f - alpha) * motor_rpm;
            
            // minimum measurable rpm is 1 rpm
            if (motor_rpm < MIN_RPM)
                motor_rpm = 0.0f;
        }

        float throttle = (float) adc_deadzone(adc_read()) / 4095.0f;
        float max_duty = constrainf(motor_rpm / RATED_MOTOR_RPM + MAX_DUTY_AT_STALL, 0.0f, 1.0f);
        float duty = constrainf(throttle * max_duty, 0.0f, 1.0f);
        // float duty = throttle;
        // float duty = 0.1f; 

        for (int i = 0; i < 3; i++) {
            uint channel = pwm_gpio_to_channel(pwm_pins[i]);
            uint16_t level = (duty >= 1.0f) ? WRAPVAL + 1 : (uint16_t)(duty * WRAPVAL);
            pwm_set_chan_level(pwm_slices[i], channel, level);
        }

        uint32_t save = spin_lock_blocking(telem_lock);
        latest_telem.ts_us = time_us_32();
        latest_telem.motor_rpm = motor_rpm;
        // latest_telem.throttle = throttle;
        latest_telem.throttle = duty;
        spin_unlock(telem_lock, save);
    }
}