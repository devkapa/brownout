// POLL4 (release blocker 39): shiftIn (arduino:avr 1.8.7 wiring_shift.c) from a 74HC165 the board clocks, whose
// parallel inputs and DS move with signal generators between frames. D12 rises at the start (a 74HC04 marks it);
// each frame pulses /PL (D8) low then reads Q7 (D10) with shiftIn on CP (D9), and stamps the frame with micros()
// since D12 rose. Prints "S t v" per frame. shiftIn raises CP before each read, so read i sees the bit after i + 1
// rising edges: D6..D0 then DS as sampled at the first edge.
const int plPin = 8, cpPin = 9, dataPin = 10, markPin = 12;
const uint8_t N = 24;
uint32_t t[N];
uint8_t v[N];
void setup() {
  Serial.begin(115200);
  pinMode(plPin, OUTPUT);
  pinMode(cpPin, OUTPUT);
  pinMode(dataPin, INPUT);
  pinMode(markPin, OUTPUT);
  digitalWrite(plPin, HIGH);
  digitalWrite(cpPin, LOW);
  digitalWrite(markPin, HIGH);
  uint32_t m0 = micros();
  for (uint8_t i = 0; i < N; i++) {
    t[i] = micros() - m0;
    digitalWrite(plPin, LOW);
    digitalWrite(plPin, HIGH);
    v[i] = shiftIn(dataPin, cpPin, MSBFIRST);
    delayMicroseconds(150);
  }
  for (uint8_t i = 0; i < N; i++) { Serial.print("S "); Serial.print(t[i]); Serial.print(' '); Serial.println(v[i]); }
}
void loop() {}
