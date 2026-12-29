# RFM219SW Somfy RTS receive monitor

PlatformIO project for a Raspberry Pi Pico / RP2040 and an RFM219SW module
based on the CMT2219A. It writes the CMT2219A's 62-register RFPDK profile
over SPI, then decodes the module's demodulated DATA output. Complete 80-bit
frames are printed and checked using the reference decoder's checksum.
The project does not transmit.

## Hardware

Wire the module's CMT2219A SPI and data pins to the Pico:

| Pico | RFM219SW / CMT2219A |
| --- | --- |
| 3V3(OUT) | VDD |
| GND | GND |
| GP2 | SCL / SPI clock |
| GP3 | SDA / SPI MOSI, through a 1 kOhm series resistor |
| GP4 | SDA / SPI MISO, direct |
| GP5 | CSB |
| GP6 | GPO4 (DOUT) / demodulated data output |
| GP7 | FCSB, keep high in normal receive mode |
| GP8 | Matched-command pulse output, active high for 100 ms |

Use the module's pin labels and its datasheet: board revisions can differ.
The CMT2219A uses a 3+1-wire SPI interface with a shared SDA data pin; the
series resistor isolates the Pico's MOSI output while the receiver drives
data during reads. The CMT2219A is a 1.8-3.6 V device; do not connect 5 V
logic or supply.
Attach an appropriate 433 MHz antenna and observe local radio regulations.
GP8 pulses for 100 ms when a checksum-valid frame has remote ID `0x9c32`.
The button ID is not currently filtered; `TargetButtonId` in `src/main.cpp` is
defined but unused. GP8 is a logic-level signal; use a suitable driver for
external loads. Frame processing is paused during the output pulse and resumes
afterward; the edge interrupt remains attached.

## Decoding

The receiver measures pulse durations on both edges of GP6. It holds a pulse
back by one edge so a spike of 100 us or less can be folded into the
surrounding pulse. Polling also releases a pending pulse once the line has
been at the opposite level for more than 100 us, without waiting for another
edge. The detector then progresses through these stages:

1. **Hardware sync:** look for at least four consecutive preamble pulses.
2. **Software sync:** allow additional preamble pulses, then require a high
   software-sync pulse. Other durations or levels reset detection.
3. **Payload:** discard the low half-symbol after software sync, then decode
   80 Manchester bits, most significant bit first. Low-to-high represents
   `1`; high-to-low represents `0`. Invalid timing or a missing mid-symbol
   transition resets detection. The final bit is taken from its first half,
   since its second half can merge into the inter-frame gap.
4. **Frame ready:** the main loop de-obfuscates the bytes, checks the checksum
   and prints the fields. A checksum-invalid frame or a different remote ID
   is ignored; otherwise the button ID is returned and processing is paused
   until `resumeReception()`.

The timing windows are specific to this receiver and are in microseconds:

| Pulse | Accepted duration |
| --- | --- |
| Preamble | greater than 2200 and less than 2900 |
| Software sync (high) | greater than 4000 and less than 5500 |
| One payload half-symbol | greater than 400 and less than 960 |
| Two payload half-symbols | 960 or greater and less than 1700 |

### Frame fields and checksum

After Manchester decoding, the first byte is retained and each subsequent
byte is XORed with the preceding *received* byte. The resulting 10-byte frame
is interpreted as follows:

| Byte offsets | Field |
| --- | --- |
| 0 | Key |
| 1 | Checksum |
| 2-3 | Counter, high byte first |
| 4 | Button ID |
| 5-6 | Remote ID, high byte first |
| 7-9 | Data printed as constant data |

For checksum validation, the implementation temporarily substitutes `0xa3`
for the key and zero for the checksum byte. It XORs each byte and its
upper nibble, takes the low nibble of the result, and expects the received
checksum byte to equal `0xf0` OR that nibble. The received key is preserved.

In the recorded capture examined during development, one repeated frame
decoded but failed this checksum, so it was rejected. The reason is not yet
established; a missed first frame may therefore result in a missed press.
