<!-- OVERVIEW_START -->
> **4 Analog Inputs (ADS1115) - IoTextra Analog**
>
> 4-channel differential analog input module · 16-bit ADC (ADS1115) · up to 860 SPS · I²C only
>
> Voltage: 0–0.5V · 0–5V · 0–10V · ±0.5V · ±5V · ±10V
>
> Current: 0–20mA · 4–20mA · ±20mA · 0–40mA
>
> HOST and Qwiic connectors · 47×56 mm · 5 VDC supply
>
> Works with Raspberry Pi, Raspberry Pi Pico / Pico 2 (RP2040 / RP2350) and ESP32
>
> DIN-rail mounting: A 3D-printable DIN-rail mounting tray is available, <a href="https://www.printables.com/model/1802141-din-rail-mount-for-make-things-happy-iotextra">view on Printables</a>
>
> IoTextra Analog is a 4-channel differential analog input module built on two 16-bit ADS1115 delta-sigma ADCs from Texas Instruments, each serving two channels. Every channel is configured for voltage (0–0.5 V, 0–5 V, 0–10 V, ±0.5 V, ±5 V, ±10 V) or current (0–20 mA, 4–20 mA, ±20 mA, 0–40 mA), and its gain resistor (24.95 kΩ or 49.9 kΩ) is selected by a pair of solder jumpers. An op-amp input stage referenced to a REF3425 2.5 V precision source, the ADC's programmable gain amplifier and a dedicated TPS62173 analog supply keep the measurement accurate to the ADC resolution. Each ADC samples at up to 860 SPS, about 430 SPS per channel when both of its channels are scanned. The module is accessed over I²C only, through the Qwiic connectors or the HOST-P12 connector; ADC addresses are set by solder jumpers, and the ALERT/RDY signals are routed to HOST. Two precision grades, STD and Lite, differ only in the tolerance of the passive components. 5 V supply with reverse polarity protection.
>
> Part of the <a href="https://makethingshappy.io/collections/iotextra">IoTextra series</a>, which serves as a fundamental building block of our ecosystem and embodies the <a href="https://makethingshappy.io/pages/platform-philosophy-from-prototype-to-industrial-series">Make Things Happy Philosophy</a>. It is engineered to bridge the gap between rapid prototyping and industrial-grade reliability.
>
> Compatible with IoTsmart and IoTbase · <a href="https://github.com/makethingshappy/iotextra-analog/tree/main/Analog">Open Hardware</a>
>
> Hardware license: <a href="https://github.com/makethingshappy/iotextra-analog/blob/main/LICENSE_HARDWARE.md">CC BY-SA 4.0</a>
<!-- OVERVIEW_END -->

![software](6-logo.svg)

## SKU

See [SKU.md](SKU.md)

## Version history

| Version | Notes |
|---|---|
| 3.12 | Precision Lite/STD option introduced (lower-cost passive components); minor layout revision |
| 3.11 | Initial GitHub release |
