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
#define STEP2_PIN 4       // GPIO pin for STEP signal
#define DIR2_PIN 5        // GPIO pin for DIR signal (controlled by PIO side-set)
#define STEP3_PIN 6       // GPIO pin for STEP signal
#define DIR3_PIN 7        // GPIO pin for DIR signal (controlled by PIO side-set)
#define STEP4_PIN 8       // GPIO pin for STEP signal
#define DIR4_PIN 9        // GPIO pin for DIR signal (controlled by PIO side-set)

// PIO instance

int main() {
    // Setup serial port
    setup_default_uart(); // uart0, 9600);
    uart_init(uart0, 115200);

    // Load PIO program
    uint offset = pio_add_program(pio0, &stepper_program);
    
    // Get state machine
    uint sm = pio_claim_unused_sm(pio0, true);
    uint sm2 = pio_claim_unused_sm(pio0, true);
    uint sm3 = pio_claim_unused_sm(pio0, true);
    uint sm4 = pio_claim_unused_sm(pio0, true);
    printf("sm %d sm2 %d\n", sm, sm2);
    
    // Initialize with base frequency (e.g., 1000 Hz) and direction pin
    stepper_program_init(pio0, sm, offset, STEP_PIN, DIR_PIN, 1000.0f);
    stepper_program_init(pio0, sm2, offset, STEP2_PIN, DIR2_PIN, 1000.0f);
    stepper_program_init(pio0, sm3, offset, STEP3_PIN, DIR3_PIN, 1000.0f);
    stepper_program_init(pio0, sm4, offset, STEP4_PIN, DIR4_PIN, 1000.0f);
    
    printf("Stepper motor controller started!\n");
    
    uint32_t loop_count = 0;
    
    //stepper_set_params(pio0, sm2, 100, 1);
    int freqs[] = {1000,10000,100000,1000000};
    int directions[] = {1,1,1,1};
    int delay = 0;
    stepper_set_params(pio0, sm, freqs[0], directions[0]);
    stepper_set_params(pio0, sm2, freqs[1], directions[1]);
    stepper_set_params(pio0, sm3, freqs[2], directions[2]);
    stepper_set_params(pio0, sm4, freqs[3], directions[3]);

    int32_t last_counts[4] = {0};
    uint64_t last_timestamp_us = 0;
    
    while (true) {
        int c = getchar_timeout_us(100);
        if(c != PICO_ERROR_TIMEOUT) {
            if(c=='0') {
                freqs[0] = 0;
                printf("Stopping stepping.\n");
            }
            else if(c=='+') freqs[0] += 100;
            else if (c=='-') freqs[0] -= 100;
            else if (c=='*') freqs[0] *= 2;
            else if (c=='/') freqs[0] /= 2;
            else if (c=='d') delay += 1;
            else if (c=='D') delay -= 1;
            else if (c=='f') {
                directions[0] = 1;
            }
            else if (c=='r') {
                directions[0] = 0;
            }
            //if(freq < 1) freq = 1;
            stepper_set_params(pio0, sm, freqs[0], directions[0]);
        }

        if(loop_count % 10000 == 0) {
            uint64_t current_timestamp_us = time_us_64();
            for(int k=0;k<4;k++) {
                int32_t current_count = stepper_get_step_count_blocking(pio0, k);
                int32_t delta = (current_count - last_counts[k]);

                float actual_frequency = 0.0f;
                if (last_timestamp_us != 0 && current_timestamp_us > last_timestamp_us) {
                    uint64_t time_delta_us = current_timestamp_us - last_timestamp_us;
                    if (time_delta_us > 0) {
                        actual_frequency = (float)delta * 1000000.0f / (float)time_delta_us;
                    }
                }

                last_counts[k]  = current_count;

                printf("count: %10d delta: %10d set_freq: %d Hz actual_freq: %.2f Hz\n",
                    current_count, delta, freqs[k], actual_frequency);
            }
            last_timestamp_us = current_timestamp_us;
        }
        //sleep_ms(20);
        loop_count++;
    }
    
    return 0;
}
