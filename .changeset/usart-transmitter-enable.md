---
"brownout": patch
---

- An Arduino Uno's or Nano's serial port no longer sends while its transmitter is off (UCSR0B.TXEN0). A byte written to UDR0 then waits, with UDRE0 clear, and goes out when the transmitter is enabled. Clearing TXEN0 lets the frame going out and any byte written behind it finish. The core and classic change alike.
- A sketch that prints without `Serial.begin()` therefore shows nothing, and stops in `Serial.print` once the 64-byte buffer is full. It used to show its text.
- On the core, a board with no sketch no longer fills the serial output with 0x00 bytes some seconds after power-on.
