// The most reads after drives a sketch can make: D5 toggles and D6, behind an RC, is read, without end and without
// using what was read.
void setup() {
  pinMode(5, OUTPUT);
}

void loop() {
  noInterrupts();
  for (;;) {
    PIND = _BV(5);
    (void)PIND;
  }
}
