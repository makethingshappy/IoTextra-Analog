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

<!-- docs-sync:badges -->
[![Node-RED](https://img.shields.io/badge/Node--RED-8f0000)](#software) [![MQTT](https://img.shields.io/badge/MQTT-0c447c)](#software) [![Blynk](https://img.shields.io/badge/Blynk-007a4a)](#software) [![Tasmota](https://img.shields.io/badge/Tasmota-d4680a)](#software) [![Home Assistant](https://img.shields.io/badge/Home%20Assistant-0d7ab5)](#software)

<!-- PRODUCT_START -->
## Buy IoTextra Analog

[IoTextra Analog at makethingshappy.io](https://makethingshappy.io/products/iotextra-analog)
<!-- PRODUCT_END -->

<!-- SYNERGY_START -->
## Hardware Synergy

🔌 **Standalone:** Analog readings are available via the I²C bus, through the HOST connector or the Qwiic connectors. The ADC ALERT/RDY signals are routed to the HOST connector.

🧠 **Smart:** An IoTsmart module is inserted vertically into the HOST connector. Analog data and the 5V module supply are provided through HOST, powered from the IoTsmart module.

🏗 **Mezzanine:** The module is installed into an IoTbase carrier board. Analog data and the 5V module supply are provided through HOST.
<!-- SYNERGY_END -->

<!-- SOFTWARE_START -->
## Software

![Node-RED](https://img.shields.io/badge/Node--RED-8f0000)
- [IoTextra Analog Node-RED example flow](https://github.com/makethingshappy/IoTflow/blob/main/Node-RED%20Examples/analog_board_flow.json)

![MQTT](https://img.shields.io/badge/MQTT-0c447c)
- [IoTextra Analog MQTT example (Node-RED flow)](https://github.com/makethingshappy/IoTflow/blob/main/Node-RED%20Examples/analog_board_flow.json)

![Blynk](https://img.shields.io/badge/Blynk-007a4a)
- [IoTextra Analog Node-RED + Blynk example flow](https://github.com/makethingshappy/IoTflow/blob/main/Node-RED%20Examples/analog_board_flow_with_blynk.json)

![Tasmota](https://img.shields.io/badge/Tasmota-d4680a)
- [IoTextra Analog Tasmota template for IoTsmart ESP32-S3](https://github.com/makethingshappy/IoThome/blob/main/Tasmota_Templates/IoTsmart_ESP32-S3.md#iotextra-analog)
- [IoTextra Analog Tasmota template for IoTsmart XIAO + XIAO ESP32-S3](https://github.com/makethingshappy/IoThome/blob/main/Tasmota_Templates/IoTsmart_XIAO_XIAO-ESP32-S3.md#iotextra-analog)
- [IoTextra Analog Tasmota template for IoTbase NANO + Waveshare ESP32-S3-NANO](https://github.com/makethingshappy/IoThome/blob/main/Tasmota_Templates/IoTbase_Nano.md#iotextra-analog)
- [IoTextra Analog Tasmota template for IoTbase Feather + Adafruit ESP32-C6 Feather](https://github.com/makethingshappy/IoThome/blob/main/Tasmota_Templates/IoTbase_Feather.md#iotextra-analog)

![Home Assistant](https://img.shields.io/badge/Home%20Assistant-0d7ab5)
- [IoTextra Analog ESPHome config for IoTsmart ESP32-S3](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTsmart_ESP32-S3/iotextra-analog-v3-12-iotsmart-esp32s3-v2-01-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTsmart XIAO + XIAO ESP32-S3](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTsmart_XIAO_XIAO-ESP32-S3/iotextra-analog-v3-12-iotsmart-xiao-v2-01-xiao-esp32s3-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTbase PICO v.3.05 + Raspberry Pi Pico W](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTbase_PICO_Raspberry-Pi-Pico-W/iotextra-analog-v3-12-iotbase-pico-v3-05-pico-w-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTbase PICO v.3.06 + Raspberry Pi Pico W](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTbase_PICO_Raspberry-Pi-Pico-W/iotextra-analog-v3-12-iotbase-pico-v3-06-pico-w-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTbase PICO v.3.05 + Raspberry Pi Pico 2 W](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTbase_PICO_Raspberry-Pi-Pico-2-W/iotextra-analog-v3-12-iotbase-pico-v3-05-pico2-w-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTbase PICO v.3.06 + Raspberry Pi Pico 2 W](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTbase_PICO_Raspberry-Pi-Pico-2-W/iotextra-analog-v3-12-iotbase-pico-v3-06-pico2-w-i2c.yaml)
- [IoTextra Analog ESPHome config for IoTbase NANO + Waveshare ESP32-S3-NANO](https://github.com/makethingshappy/MTH-for-ESPHome/blob/main/Configs/IoTbase_NANO_Waveshare-ESP32-S3-NANO/iotextra-analog-v3-12-iotbase-nano-v3-06-ws-esp32s3-nano-i2c.yaml)
<!-- SOFTWARE_END -->

## SKU

See [SKU.md](SKU.md)

## Version history

| Version | Notes |
|---|---|
| 3.12 | Precision Lite/STD option introduced (lower-cost passive components); minor layout revision |
| 3.11 | Initial GitHub release |
