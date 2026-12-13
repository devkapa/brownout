// A 74LS161 clocked by D2 with short pulses (two back-to-back digitalWrites, a few us wide), its QA-QD into a CD4511
// driving a common-cathode 7-segment. D3 pulses /CLR once a second. The counter wraps at 16; the 4511 blanks 10-15.
const int CLK = 2;
const int CLR = 3;

void setup() {
  pinMode(CLK, OUTPUT);
  pinMode(CLR, OUTPUT);
  digitalWrite(CLK, LOW);
  digitalWrite(CLR, LOW);
  delayMicroseconds(530);
  digitalWrite(CLR, HIGH);
}

void loop() {
  for (int i = 0; i < 13; i++) {
    delay(37);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  delayMicroseconds(1730);
  digitalWrite(CLR, LOW);
  delayMicroseconds(70);
  digitalWrite(CLR, HIGH);
}
