// UNJUDGED2 (board-ground): a board's levels and ADC readings, taken against its own GND, printed once.
// D2 and D3 plain inputs (a 10k to GND, a 10k to 5V), ADC channels 0 and 7 (A0 on an Uno, A7 on a Nano) on a 10k/10k
// divider of the board's 5V. ATmega328P (Atmel 7810D-AVR-01/15) 24.7: ADC = VIN * 1024 / VREF, VREF = AVCC.
void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT);
  pinMode(3, INPUT);
  delay(2);
  int d2 = digitalRead(2), d3 = digitalRead(3);
  int a0 = analogRead(0), a7 = analogRead(7);
  Serial.print("L ");
  Serial.print(d2); Serial.print(' ');
  Serial.print(d3); Serial.print(' ');
  Serial.print(a0); Serial.print(' ');
  Serial.println(a7);
}
void loop() {}
