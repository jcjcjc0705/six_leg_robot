// Test firmware: the lower GPS (MAX-M10S) on the GPIO header, GP42 (our TX, to its R) and GP43 (our RX,
// from its T), bridged to the board's USB serial port both ways at 38400 baud, through PIO UARTs: the
// RP2350 has two hardware UARTs, which the upper GPS (UART1) and the host side don't leave for this one.
// GP42-43 are past GPIO 31, so the PIO's GPIO window is moved to 16-47
// (pio_claim_free_sm_and_add_program_for_gpio_range does it).
#include <stdio.h>

#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "uart_rx.pio.h"
#include "uart_tx.pio.h"

#define GPS_TX_PIN 42
#define GPS_RX_PIN 43
#define GPS_BAUD 38400

int main(void) {
    stdio_init_all();

    PIO tx_pio, rx_pio;
    uint tx_sm, rx_sm, tx_offset, rx_offset;
    hard_assert(pio_claim_free_sm_and_add_program_for_gpio_range(&uart_tx_program, &tx_pio, &tx_sm, &tx_offset,
                                                                 GPS_TX_PIN, 1, true));
    uart_tx_program_init(tx_pio, tx_sm, tx_offset, GPS_TX_PIN, GPS_BAUD);
    hard_assert(pio_claim_free_sm_and_add_program_for_gpio_range(&uart_rx_program, &rx_pio, &rx_sm, &rx_offset,
                                                                 GPS_RX_PIN, 1, true));
    uart_rx_program_init(rx_pio, rx_sm, rx_offset, GPS_RX_PIN, GPS_BAUD);

    while (true) {
        int b;
        while ((b = uart_rx_program_getc_nb(rx_pio, rx_sm)) >= 0) {
            putchar_raw(b);
        }
        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT) {
            uart_tx_program_putc(tx_pio, tx_sm, (char)c);
        }
    }
}
