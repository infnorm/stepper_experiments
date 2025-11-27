/**
 * Stepper Motor Control Example using PIO
 * 
 * This example demonstrates how to use the PIO state machine to control
 * a stepper motor with adjustable frequency and step counting.
 */

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "stepper.pio.h"
#include <stdio.h>

// Pin definitions
#define STEP_PIN 2       // GPIO pin for STEP signal
#define DIR_PIN 3        // GPIO pin for DIR signal (controlled by PIO side-set)

// PIO instance

int main() {
    // Setup serial port
    setup_default_uart(); // uart0, 9600);
    uart_init(uart0, 115200);

    // Load PIO program
    uint offset = pio_add_program(pio0, &stepper_program);
    
    // Get state machine
    uint sm = pio_claim_unused_sm(pio0, true);
    
    // Initialize with base frequency (e.g., 1000 Hz) and direction pin
    stepper_program_init(pio0, sm, offset, STEP_PIN, DIR_PIN, 1000.0f);
    
    printf("Stepper motor controller started!\n");
    
    uint32_t loop_count = 0;
    bool current_direction = false; // false = forward, true = reverse
    //uint32_t current_multiplier = 50; // Track current speed setting
    
    //stepper_set_params(pio0, sm, 0.5);
    int freq = 500;
    int delay = 0;
    stepper_set_freq(pio0, sm, freq, 1);

    int32_t last_count = 0;
    uint64_t last_timestamp_us = 0;
    
    while (true) {
        int c = getchar_timeout_us(100);
        if(c != PICO_ERROR_TIMEOUT) {
            if(c=='0') {
                stepper_set_delay(pio0, sm, 0, 0);
                printf("Stopping stepping.\n");
                continue;
            }
            else if(c=='+') freq += 100;
            else if (c=='-') freq -= 100;
            else if (c=='*') freq *= 2;
            else if (c=='/') freq /= 2;
            else if (c=='d') delay += 1;
            else if (c=='D') delay -= 1;
            else if (c=='f') {
                current_direction = 1;
                stepper_set_delay(pio0, sm, 0, 0);
            }
            else if (c=='r') {
                current_direction = 0;
                stepper_set_delay(pio0, sm, 0, 0);
            }
            if(freq < 1) freq = 1;
            stepper_set_freq(pio0, sm, freq, current_direction);
        }

        if(loop_count % 10000 == 0) {
            int32_t current_count = stepper_get_step_count_blocking(pio0, sm);
            uint64_t current_timestamp_us = time_us_64();
            int32_t delta = (current_count - last_count);
            
            float actual_frequency = 0.0f;
            if (last_timestamp_us != 0 && current_timestamp_us > last_timestamp_us) {
                uint64_t time_delta_us = current_timestamp_us - last_timestamp_us;
                if (time_delta_us > 0) {
                    actual_frequency = (float)delta * 1000000.0f / (float)time_delta_us;
                }
            }
            
            last_count = current_count;
            last_timestamp_us = current_timestamp_us;
            
            printf("count: %10d delta: %10d set_freq: %d Hz actual_freq: %.2f Hz\n", 
                   current_count, delta, freq, actual_frequency);
        }
        //sleep_ms(20);
        loop_count++;
    }
    
    return 0;
}
