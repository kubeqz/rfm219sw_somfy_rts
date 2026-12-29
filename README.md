# RFM219SW Somfy RTS receive monitor

PlatformIO project for a Raspberry Pi Pico / RP2040 and an RFM219SW module
based on the CMT2219A. It writes the CMT2219A's 62-register RFPDK profile
over SPI, then decodes the module's demodulated DATA output in the edge
interrupt. Spikes of 100 us or less are filtered out, and a staged detector
looks for the hardware sync preamble, then the software sync, then the 80
Manchester payload symbols. Complete frames are de-obfuscated and checked with
the reference decoder's checksum. Frames that fail it are rejected, and the
parsed fields are printed.
The project does not transmit or replay.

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
GP8 pulses when the decoded remote ID is `0x9c32` and the button ID is `0xe0`.
It is a logic-level signal; use a suitable driver for external loads. After a
match, data-edge capture is disabled for one second before reception resumes.
