// Test firmware: the upper GPS (MAX-M10S) on the GPIO header, GP40 (our TX, to its R) and GP41 (our RX,
// from its T), bridged to the board's own USB serial port both ways, at the M10's factory 38400 baud.
// It shows the GPS answers (NMEA, $G..., once a second; mostly empty fields without a fix indoors)
// before the real firmware. picotool can reboot it into BOOTSEL to flash again (pico_stdio_usb's reset
// interface).
#include <stdio.h>

#include "hardware/uart.h"
#include "pico/stdlib.h"

#define GPS_UART uart1
#define GPS_TX_PIN 40
#define GPS_RX_PIN 41
#define GPS_BAUD 38400

int main(void) {
    stdio_init_all();
    uart_init(GPS_UART, GPS_BAUD);
    gpio_set_function(GPS_TX_PIN, UART_FUNCSEL_NUM(GPS_UART, GPS_TX_PIN));
    gpio_set_function(GPS_RX_PIN, UART_FUNCSEL_NUM(GPS_UART, GPS_RX_PIN));
    while (true) {
        while (uart_is_readable(GPS_UART)) {
            putchar_raw(uart_getc(GPS_UART));
        }
        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT) {
            uart_putc_raw(GPS_UART, (char)c);
        }
    }
}
