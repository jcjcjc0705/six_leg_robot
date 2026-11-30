// Arduino Mega 2560: the six GP2Y0A02YK0F (A0-A5) to the MANGO X4 board (gp2y0a02_ir README).
//
// Reads the six inputs every 5 ms and keeps each one's median of its last 3 reads: a value that is
// changing is unsteady for up to 5 ms, the median drops it. Every 10 ms a frame goes out on Serial1
// (TX1, pin 18, 115200 baud, through the 5 V -> 3.3 V divider to the board's GP44):
//
//   A5 5A | seq u8 | 6 x u16 raw ADC (little-endian, 0-1023 of the 5 V reference) | CK_A CK_B
//
// 17 bytes; CK_A CK_B: the 8-bit Fletcher over bytes 2..14, as in a UBX frame.
//
// The raw values go up; turning them into metres is the AIPC's (one calibration, in the repo).
// Serial (the Mega's own USB) prints them as text 5 times a second, for the serial monitor.

const uint8_t PINS[6] = {A0, A1, A2, A3, A4, A5};
const unsigned long SAMPLE_US = 5000;    // 200 reads a second
const unsigned long FRAME_US = 10000;    // 100 frames a second
const unsigned long PRINT_MS = 200;

uint16_t history[6][3];
uint8_t slot = 0;
uint8_t seq = 0;

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return a > b ? a : b;
}

static uint16_t value(uint8_t i) {
  return median3(history[i][0], history[i][1], history[i][2]);
}

static void sample() {
  for (uint8_t i = 0; i < 6; i++) {
    history[i][slot] = analogRead(PINS[i]);
  }
  slot = (slot + 1) % 3;
}

static void send_frame() {
  uint8_t frame[17];
  frame[0] = 0xA5;
  frame[1] = 0x5A;
  frame[2] = seq++;
  for (uint8_t i = 0; i < 6; i++) {
    uint16_t v = value(i);
    frame[3 + 2 * i] = v & 0xFF;
    frame[4 + 2 * i] = v >> 8;
  }
  uint8_t a = 0, b = 0;
  for (uint8_t i = 2; i < 15; i++) {
    a += frame[i];
    b += a;
  }
  frame[15] = a;
  frame[16] = b;
  Serial1.write(frame, sizeof frame);
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
  for (uint8_t k = 0; k < 3; k++) {
    sample();
  }
}

void loop() {
  static unsigned long next_sample = micros(), next_frame = micros();
  static unsigned long next_print = millis();
  unsigned long now = micros();
  if ((long)(now - next_sample) >= 0) {
    next_sample += SAMPLE_US;
    sample();
  }
  if ((long)(now - next_frame) >= 0) {
    next_frame += FRAME_US;
    send_frame();
  }
  if ((long)(millis() - next_print) >= 0) {
    next_print += PRINT_MS;
    for (uint8_t i = 0; i < 6; i++) {
      Serial.print(i ? ' ' : 'A');
      Serial.print(value(i));
    }
    Serial.println();
  }
}
