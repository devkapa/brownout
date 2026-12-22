// Reads straight after writes, over many engine steps. What each line prints is in mcu-pin-sync.test.ts.
volatile unsigned rising, changes;
ISR(INT0_vect) { rising++; }
ISR(PCINT2_vect) { changes++; }

int analogOf(byte pin, byte level) {
  digitalWrite(pin, level);
  return analogRead(pin);
}

void setup() {
  Serial.begin(115200);
  delay(3);

  // D8 drives D2 through logic: ten pulses, each edge followed by one read, are ten rising edges and twenty changes.
  DDRB |= _BV(0);
  delay(1);
  EICRA = 3; EIFR = 1; EIMSK = 1;
  PCMSK2 = _BV(2); PCIFR = 7; PCICR = 4;
  byte read = 0;
  for (byte i = 0; i < 10; i++) {
    PORTB |= _BV(0); asm volatile("nop"); read += (PIND >> 2) & 1;
    delay(2);
    PORTB &= ~_BV(0); asm volatile("nop"); read += (PIND >> 2) & 1;
    delay(2);
  }
  EIMSK = 0; PCICR = 0;
  Serial.print("edges ");
  Serial.print(rising); Serial.print(' '); Serial.print(changes); Serial.print(' '); Serial.println(read);

  // D5 charges D6 through an RC: the shortest and longest of 20 charges, in 62.5 ns ticks, and how often D6 fell back
  // in the 60 us after it read high.
  pinMode(5, OUTPUT);
  TCCR1A = 0; TCCR1B = 1;
  unsigned least = 65535, most = 0, fell = 0;
  for (byte i = 0; i < 20; i++) {
    noInterrupts();
    TCNT1 = 0;
    PORTD |= _BV(5);
    while (!(PIND & _BV(6)) && TCNT1 < 30000) {}
    unsigned t = TCNT1;
    while (TCNT1 < t + 960) if (!(PIND & _BV(6))) { fell++; break; }
    interrupts();
    least = min(least, t); most = max(most, t);
    PORTD &= ~_BV(5);
    delayMicroseconds(1013);
  }
  Serial.print("charge ");
  Serial.print(least); Serial.print(' '); Serial.print(most); Serial.print(' '); Serial.println(fell);

  // The ADC on a pin the board itself drives.
  pinMode(A0, OUTPUT);
  int high = analogOf(A0, HIGH), low = analogOf(A0, LOW);
  Serial.print("own ");
  Serial.print(high); Serial.print(' '); Serial.println(low);
  Serial.println("done");
}

void loop() {}
