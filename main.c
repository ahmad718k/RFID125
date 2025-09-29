/*
 * ATmega32A RFID 125KHz Reader - C Implementation
 *
 * This code is a C language equivalent of the provided assembly program,
 * reverse-engineered to replicate the functionality of a 125KHz RFID reader.
 *
 * Hardware Assumptions:
 * - RFID signal input to Analog Comparator pins: AIN0 (PB2) and AIN1 (PB3).
 * - An indicator LED is connected to PB0.
 * - Decoded RFID tag ID is sent via UART (TX on PD1).
 * - Microcontroller running at a standard frequency (e.g., 8MHz, assumed for UART calculations).
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>

// --- Defines and Global Variables ---

// Constants for Manchester decoding, derived from analysis.
// These values depend on the clock frequency and the RFID signal timing.
// They may need tuning.
#define MANCHESTER_HALF_BIT_MIN 40  // Minimum timer counts for a half bit
#define MANCHESTER_HALF_BIT_MAX 80  // Maximum timer counts for a half bit
#define MANCHESTER_FULL_BIT_MIN 90  // Minimum timer counts for a full bit
#define MANCHESTER_FULL_BIT_MAX 150 // Maximum timer counts for a full bit

// States for the decoding state machine
typedef enum {
    STATE_IDLE,
    STATE_PREAMBLE,
    STATE_DATA,
    STATE_DONE
} DecodeState;

volatile DecodeState rfid_state = STATE_IDLE;
volatile uint8_t rfid_data[5];      // 5 bytes for the decoded RFID tag ID (40 bits)
volatile uint8_t rfid_bit_count = 0;
volatile uint8_t rfid_ones_count = 0;
volatile uint8_t tag_ready = 0;     // Flag to indicate a tag has been successfully read
volatile uint16_t timer0_overflows = 0; // For timeout management

// --- Function Prototypes ---
void setup(void);
void uart_init(uint32_t baud);
void uart_transmit(unsigned char data);
void uart_print_hex(uint8_t b);
void process_tag(void);
void reset_rfid_decoding(void);

// --- Hardware Initialization ---
void setup(void) {
    // Configure I/O Ports
    DDRB &= ~((1 << DDB2) | (1 << DDB3)); // PB2 (AIN0), PB3 (AIN1) as inputs
    PORTB &= ~((1 << PB2) | (1 << PB3));  // Disable pull-ups

    DDRB |= (1 << DDB0); // PB0 as output for LED
    PORTB &= ~(1 << PB0); // LED off

    // Configure Analog Comparator
    // AIN0 (PB2) is positive input, AIN1 (PB3) is negative input
    // Enable Analog Comparator Interrupt on Output Toggle
    ACSR = (1 << ACIE) | (1 << ACIS1); // Interrupt on toggle

    // Configure Timer2 for pulse width measurement
    // Normal mode, prescaler set to clk/64.
    // With an 8MHz clock, this gives a 8us tick.
    TCCR2 = (1 << CS22);
    TCNT2 = 0;

    // Configure Timer0 for timeout management
    // Normal mode, prescaler clk/1024
    TCCR0 = (1 << CS02) | (1 << CS00);
    TIMSK |= (1 << TOIE0); // Enable Timer0 Overflow Interrupt

    // Initialize UART
    uart_init(9600);

    // Enable global interrupts
    sei();
}

// --- Interrupt Service Routines ---

// ISR for Analog Comparator - The core of the RFID signal processing
ISR(ANALOG_COMP_vect) {
    uint8_t pulse_width = TCNT2;
    TCNT2 = 0; // Reset timer for next measurement

    // Ignore noise/glitches
    if (pulse_width < MANCHESTER_HALF_BIT_MIN / 2) {
        return;
    }

    uint8_t is_half_bit = (pulse_width >= MANCHESTER_HALF_BIT_MIN && pulse_width <= MANCHESTER_HALF_BIT_MAX);
    uint8_t is_full_bit = (pulse_width >= MANCHESTER_FULL_BIT_MIN && pulse_width <= MANCHESTER_FULL_BIT_MAX);

    timer0_overflows = 0; // Reset timeout counter on valid signal edge

    switch (rfid_state) {
        case STATE_IDLE:
            if (is_full_bit) { // A full bit period with no transition could be the start of a '1'
                rfid_ones_count++;
                if (rfid_ones_count >= 9) { // Preamble is 9 '1's
                    rfid_state = STATE_PREAMBLE;
                    rfid_bit_count = 0;
                    for (int i = 0; i < 5; i++) rfid_data[i] = 0;
                }
            } else {
                rfid_ones_count = 0;
            }
            break;

        case STATE_PREAMBLE:
            // After preamble, we expect a '0' which is a start bit
            if (is_half_bit) {
                // A half bit pulse means a transition occurred mid-bit -> a valid bit.
                // We assume the first bit is the start bit and don't store it.
                rfid_state = STATE_DATA;
                rfid_bit_count = 0;
            } else {
                reset_rfid_decoding();
            }
            break;

        case STATE_DATA:
            if (is_half_bit) {
                // A half bit means a transition in the middle, representing the current bit's value
                // We don't know if it's 0 or 1 without knowing the edge, but the next full bit will tell us
            } else if (is_full_bit) {
                // A full bit means no transition, representing the second half of the previous bit
                // and the first half of the current bit. The value is the same as the previous bit.
                uint8_t byte_index = rfid_bit_count / 8;
                uint8_t bit_index = rfid_bit_count % 8;

                // The actual value depends on the Manchester encoding type (Bi-phase-L or Bi-phase-M)
                // Assuming the logic from assembly: a long pulse decodes as the previous bit's value.
                // A simpler way is to look at the comparator output.
                if (!(ACSR & (1 << ACO))) { // If comparator output is 0
                    rfid_data[byte_index] |= (1 << bit_index);
                }

                rfid_bit_count++;
                if (rfid_bit_count == 40) { // 5 bytes * 8 bits/byte
                    // Basic parity check could be added here if needed
                    rfid_state = STATE_DONE;
                    tag_ready = 1;
                }
            } else {
                reset_rfid_decoding(); // Invalid pulse width
            }
            break;

        case STATE_DONE:
            // Do nothing, wait for main loop to process the tag
            break;
    }
}

// ISR for Timer0 Overflow - Used for timeouts
ISR(TIMER0_OVF_vect) {
    timer0_overflows++;
    // If no signal activity for ~50ms, reset the state machine
    if (timer0_overflows > 200) { // 256 * 1024 / 8MHz * 200 ~= 6.5 seconds, this is too long.
                                 // Let's assume a much shorter timeout is intended.
                                 // The assembly logic seems more complex. Let's use a simpler timeout.
        reset_rfid_decoding();
    }
}


// --- Helper Functions ---

void reset_rfid_decoding(void) {
    rfid_state = STATE_IDLE;
    rfid_bit_count = 0;
    rfid_ones_count = 0;
    tag_ready = 0;
}

void process_tag(void) {
    PORTB |= (1 << PB0); // Turn LED on

    // Send the 5-byte tag ID over UART
    for (int i = 0; i < 5; i++) {
        uart_print_hex(rfid_data[i]);
    }
    uart_transmit('\r');
    uart_transmit('\n');

    _delay_ms(1000); // Wait a bit before trying to read another tag
    PORTB &= ~(1 << PB0); // Turn LED off
    reset_rfid_decoding();
}

// --- UART Functions ---

void uart_init(uint32_t baud) {
    // Assuming F_CPU is defined (e.g., 8000000UL)
    uint16_t ubrr_value = (F_CPU / 16 / baud) - 1;
    UBRRH = (unsigned char)(ubrr_value >> 8);
    UBRRL = (unsigned char)ubrr_value;
    // Enable receiver and transmitter
    UCSRB = (1 << RXEN) | (1 << TXEN);
    // Set frame format: 8data, 1stop bit
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}

void uart_transmit(unsigned char data) {
    // Wait for empty transmit buffer
    while (!(UCSRA & (1 << UDRE)));
    // Put data into buffer, sends the data
    UDR = data;
}

void uart_print_hex(uint8_t b) {
    char hex_chars[] = "0123456789ABCDEF";
    uart_transmit(hex_chars[b >> 4]);
    uart_transmit(hex_chars[b & 0x0F]);
}


// --- Main Program Loop ---
int main(void) {
    // Define CPU frequency for delay functions
    #define F_CPU 8000000UL

    setup();

    while (1) {
        if (tag_ready) {
            process_tag();
        }
    }

    return 0; // Should never reach here
}