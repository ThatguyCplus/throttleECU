# 09: Spare MCU pins (rev 1.0)

Every MCU pin the design doesn't use reaches a header, except the pins listed under "Left out" below. Drawn in `hardware/gen/design.py`, sheet `expansion`.

Rev 1.0 moved both headers to **2.54 mm through-hole 2 x 11** and removed the 470 Ω series resistors and TVS arrays to cut parts (43 parts, `06_SAFETY_ELEMENT.md` section 6). **Each spare line now goes straight from the MCU pin to the header, so treat it as a bare MCU pin.** Each header's 3.3 V comes from its own channel through 47 Ω, which limits a short to about 70 mA, so a short there can't pull the rail down.

**Rules**
- Never join a CH-A pin to a CH-B pin. It breaks the independence argument in `06_SAFETY_ELEMENT.md` (finding F22).
- All pins are inputs at reset. Firmware must set every unused one to a defined state (internal pull or driven output).
- These lines are unfiltered, 3.3 V only and not for vehicle wiring. Anything leaving the enclosure needs its own series resistor and TVS.
- There is no current limit on these lines. Don't drive LEDs or loads directly from them beyond the MCU's own rating.
- The analog pins are limited to the analog supply.

## J-spare CH-A: F280049C, 2.54 mm 2 x 11

| Header pin | MCU pin | Name | Function |
|---|---|---|---|
| 1 | - | XP3V3_A | 3.3 V through 47 Ω |
| 2 | - | GND | |
| 3 | 52 | GPIO11 | GPIO |
| 4 | 74 | GPIO8 | GPIO |
| 5 | 76 | GPIO3 | GPIO |
| 6 | 84 | GPIO7 | GPIO |
| 7 | 90 | GPIO9 | GPIO |
| 8 | 95 | GPIO15 | GPIO |
| 9 | 96 | GPIO14 | GPIO |
| 10 | 97 | GPIO6 | GPIO |
| 11 | 6 | A6 | ADC A6 / PGA5_OF |
| 12 | 8 | B3 | ADC B3 / VDAC |
| 13 | 16 | PGA5I | PGA5_IN |
| 14 | 18 | PGA1I | PGA1_IN |
| 15 | 20 | PGA3I | PGA3_IN |
| 16 | 22 | A1 | ADC A1 / DACB_OUT |
| 17 | 30 | PGA2I | PGA2_IN |
| 18 | 38 | A9 | ADC A9 |
| 19 | 39 | B4 | ADC B4 / C8 / PGA4_OF |
| 20 | 40 | B1 | ADC B1 / A10 / C10 / PGA7_OF |
| 21 | 43 | PGA7I | PGA7_IN |
| 22 | - | GND | |

## J-spare CH-B: TMS570LS0432, 2.54 mm 2 x 11

| Header pin | MCU pin | Name | Function |
|---|---|---|---|
| 1 | - | XP3V3_B | 3.3 V through 47 Ω |
| 2 | - | GND | |
| 3 | 23 | S2CS0 | SPI2nCS0 |
| 4 | 69 | S2SOMI | SPI2SOMI |
| 5 | 70 | S2SIMO | SPI2SIMO |
| 6 | 71 | S2CLK | SPI2CLK |
| 7 | 34 | S3SOMI | SPI3SOMI |
| 8 | 35 | S3SIMO | SPI3SIMO |
| 9 | 36 | S3CLK | SPI3CLK / EQEPA |
| 10 | 37 | S3ENA | SPI3nENA / EQEPB |
| 11 | 38 | S3CS0 | SPI3nCS0 / EQEPI |
| 12 | 58 | HET28 | ADEVT / N2HET28 |
| 13 | 65 | S1SIMO | MIBSPI1SIMO |
| 14 | 66 | S1SOMI | MIBSPI1SOMI |
| 15 | 84 | ECLK | ECLK |
| 16 | 90 | HET14 | N2HET14 |
| 17 | 91 | CAN2TX | CAN2TX |
| 18 | 92 | CAN2RX | CAN2RX |
| 19 | 42 | AD0 | ADIN0 |
| 20 | 49 | AD1 | ADIN1 |
| 21 | 45 | AD21 | ADIN21 |
| 22 | - | GND | |

## Left out on purpose

| MCU | Pin | Name | Why |
|---|---|---|---|
| F280049C | 48, 49 | FLT1, FLT2 | Treated as reserved flash test pins. **Not confirmed against SPRS945: check before relying on this** |
| F280049C | 68 | GPIO18_X2 | Crystal pin. Left open because the MEMS oscillator drives X1 (from memory, also check against SPRS945) |
| TMS570LS0432 | 3, 4 | FLTP1, FLTP2 | Must stay unconnected (SPNS186C Table 4-13) |

Pin mapping above is copied from `SPARE_A` and `SPARE_B` in `design.py`. The firmware doesn't exist yet, so none of these pins has been exercised.
