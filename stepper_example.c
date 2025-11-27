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
    //uart_init(uart0, 9600);
    //gpio_set_function(0, GPIO_FUNC_UART); // TX
    //gpio_set_function(1, GPIO_FUNC_UART); // RX
    setup_default_uart(); // uart0, 9600);
    // Initialize stdio for debugging
    stdio_init_all();
    
    while (true) {
        printf("HELLO\n");
    }

    // Load PIO program
    uint offset = pio_add_program(pio0, &stepper_program);
    
    // Get state machine
    uint sm = pio_claim_unused_sm(pio0, true);
    
    // Initialize with base frequency (e.g., 1000 Hz) and direction pin
    stepper_program_init(pio0, sm, offset, STEP_PIN, DIR_PIN, 1000.0f);
    
    printf("Stepper motor controller started!\n");
    
    uint32_t last_count = 0;
    uint32_t loop_count = 0;
    bool current_direction = false; // false = forward, true = reverse
    //uint32_t current_multiplier = 50; // Track current speed setting
    
    //stepper_set_params(pio0, sm, 0.5);
    int freq = 500;
    int delay = 0;
    stepper_set_freq(pio0, sm, freq);

    while (true) {
        int c = getchar_timeout_us(100);
        if(c != PICO_ERROR_TIMEOUT) {
            if(c=='+') freq += 100;
            else if (c=='-') freq -= 100;
            else if (c=='*') freq *= 2;
            else if (c=='/') freq /= 2;
            else if (c=='d') delay += 1;
            else if (c=='D') delay -= 1;
            else if (c=='f') {
                current_direction = 1;
                //stepper_set_params(pio0, sm, current_direction);
                printf("Direction toggled to %s\n", current_direction);
            }
            else if (c=='r') {
                current_direction = 0;
                //stepper_set_params(pio0, sm, current_direction);
                printf("Direction toggled to %s\n", current_direction);
            }
            if(delay < 0) delay = 0;
            if(freq < 1) freq = 1;
            stepper_set_freq(pio0, sm, freq);
            stepper_set_delay(pio0, sm, current_direction, delay);
            printf("Frequency set to %d Hz delay is %d\n", freq, delay);
            // On any key press, toggle direction
            //current_direction = !current_direction;
            //stepper_set_params(pio0, sm, current_direction);
        }
        // Example: Change frequency every 2 seconds
        // Update both speed and direction together
        //if(loop_count % 1 == 0) {
        //current_direction = !current_direction;
        //stepper_set_params(pio0, sm, current_direction);
        //}
        if(loop_count % 10000 == 0) {
            uint32_t current_count = stepper_get_step_count_blocking(pio0, sm);
            printf("count is: %d\n", current_count);
        }
        //sleep_ms(20);
        loop_count++;
    }
    
    return 0;
}
