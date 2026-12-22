#pragma once

#include <cstdint>

// ;---------------------------------------
// ;  CMT2219A Configuration File
// ;  Configuration File
// ;  2026.12.22 14:15
// ;---------------------------------------
// ;  Mode                   = Advanced
// ;  Part Number            = CMT2219A
// ;  Operation Mode         = 0
// ;  Frequency              = 433.420 MHz
// ;  Demodulation           = OOK
// ;  Symbol Rate            = 2.40 ksps
// ;  Xtal Tolerance         = +/- 100 ppm
// ;  Xtal Stabilizing Time  = 310 us
// ;  Squelch TH             = 120
// ;  Sleep Timer            = Off
// ;  Sleep Time             = NA
// ;  Rx Timer               = Off
// ;  Rx Time                = NA
// ;  Rx Time Ext            = NA
// ;  Rx Early Exit          = Off
// ;  State After Rx Exit    = NA
// ;  System Clock Output    = Off
// ;  System Clock Frequency = NA
// ;  Wake-On Radio          = Off
// ;  Wake-On Condition      = NA
// ;  Demod Method           = Peak TH
// ;  Fixed Demod TH         = NA
// ;  Peak Drop              = On
// ;  Peak Drop Step         = 1
// ;  Peak Drop Rate         = 1 step/4 symbols
// ;  Deviation              = NA
// ;  Sync Clock Type        = NA
// ;  Data Representation    = NA
// ;  Rising Relative TH     = NA
// ;  Falling Relative TH    = NA
// ;  AFC                    = NA
// ;  Data Mode              = Direct
// ;  Packet Type            = NA
// ;  FIFO Threshold         = NA
// ;  De-Whitening Seed      = NA
// ;  DC-Free Decode         = NA
// ;  FILE CRC               = 88FA

// ;---------------------------------------
// ;  The following are the EEPROM contents
// ;---------------------------------------
// 0x2101
// 0xC8DC
// 0x0005
// 0x0000
// 0xA500
// 0x0002
// 0x1800
// 0x0000
// 0x6400
// 0x782F
// 0x9F00
// 0xD400
// 0xAA2D
// 0x0800
// 0x0100
// 0x8110
// 0x0000
// 0x8000
// 0x0019
// 0x8030
// 0x56AC
// 0xD453
// 0x4940
// 0x2D05
// 0x0318
// 0xFA12
// 0x0000
// 0xC000
// 0x0000
// 0xEB00
// 0x0000
// ;---------------------------------------
// ;  The following is the CRC result for
// ;  the above EEPROM contents
// ;---------------------------------------
// 0x88FA
// ;---------------------------------------
// ;  The following are for CMOSTEK
// ;  use, customers can ignore them
// ;---------------------------------------
// 0x0008
// 0x001F

constexpr uint8_t kCmt2219aProfile[62] = {0x01, 0x21, 0xDC, 0xC8, 0x05, 0x00, 0x00, 0x00, 0x00, 0xA5, 0x02, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00, 0x64, 0x2F, 0x78, 0x00, 0x9F, 0x00, 0xD4, 0x2D, 0xAA, 0x00, 0x08, 0x00, 0x01, 0x10, 0x81, 0x00, 0x00, 0x00, 0x80, 0x19, 0x00, 0x30, 0x80, 0xAC, 0x56, 0x53, 0xD4, 0x40, 0x49, 0x05, 0x2D, 0x18, 0x03, 0x12, 0xFA, 0x00, 0x00, 0x00, 0xC0, 0x00, 0x00, 0x00, 0xEB, 0x00, 0x00};
