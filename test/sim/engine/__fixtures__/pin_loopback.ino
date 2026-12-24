// Reads straight after writes, on pins wired back to the board. What each line prints is in mcu-pin-sync.test.ts.
void setup() {
  Serial.begin(115200);
  delay(3);

  // A pull-up turned on and read at once, on a pin with a button to ground.
  pinMode(7, INPUT_PULLUP);
  Serial.print("pull ");
  Serial.println(digitalRead(7));

  // D2 drives D3: digitalWrite then digitalRead, then a port write and a port read one instruction later.
  pinMode(2, OUTPUT);
  byte slow = 0, fast = 0;
  const byte pattern = 0xB2;
  for (byte i = 0; i < 8; i++) {
    digitalWrite(2, (pattern >> i) & 1);
    slow |= digitalRead(3) << i;
  }
  noInterrupts();
  PORTD |= _BV(2); asm volatile("nop"); fast |= (PIND & _BV(3)) ? 1 : 0;
  PORTD &= ~_BV(2); asm volatile("nop"); fast |= (PIND & _BV(3)) ? 2 : 0;
  PORTD |= _BV(2); asm volatile("nop"); fast |= (PIND & _BV(3)) ? 4 : 0;
  PORTD &= ~_BV(2); asm volatile("nop"); fast |= (PIND & _BV(3)) ? 8 : 0;
  interrupts();
  Serial.print("wire ");
  Serial.print(slow, HEX);
  Serial.print(' ');
  Serial.println(fast, HEX);

  // D4 drives the top of a 10k/10k divider read on A0.
  pinMode(4, OUTPUT);
  digitalWrite(4, HIGH);
  int high = analogRead(A0);
  digitalWrite(4, LOW);
  int low = analogRead(A0);
  Serial.print("adc ");
  Serial.print(high);
  Serial.print(' ');
  Serial.println(low);

  // D5 drives D6 through an RC: Timer1 ticks (62.5 ns) from the write to the first high read.
  pinMode(5, OUTPUT);
  TCCR1A = 0;
  TCCR1B = _BV(CS10);
  noInterrupts();
  TCNT1 = 0;
  PORTD |= _BV(5);
  while (!(PIND & _BV(6))) {}
  uint16_t ticks = TCNT1;
  interrupts();
  Serial.print("rc ");
  Serial.println(ticks);
  digitalWrite(5, LOW);

  // D8 through two 74LS04 inverters to D9, and through one to D10.
  pinMode(8, OUTPUT);
  byte twice = 0, once = 0;
  for (byte i = 0; i < 8; i++) {
    digitalWrite(8, (pattern >> i) & 1);
    twice |= digitalRead(9) << i;
    once |= digitalRead(10) << i;
  }
  Serial.print("gate ");
  Serial.print(twice, HEX);
  Serial.print(' ');
  Serial.println(once, HEX);
  Serial.println("done");
}

void loop() {}
