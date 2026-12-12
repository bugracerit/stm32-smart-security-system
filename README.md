# STM32 Smart Security & Gas Ventilation System (V8.7)

Bare-metal (register-level) embedded security and environmental monitoring system built on **STM32F10x (EasyMx PRO v7)** without HAL/STDIO overhead.

## Key Features
* **2FA Authentication:** MFRC522 RFID card scan (Soft-SPI) + 4-digit onboard keypad PIN.
* **Duress / Silent SOS Mode:** Entering `3333` silently disarms the alarm while transmitting periodic emergency alerts over UART.
* **Auto-Calibrating Gas Control:** MQ-2 sensor with dynamic clean-air baseline tracking and **TIM2 stepped PWM** exhaust fan control (0% / 45% / 75% / 100%).
* **Hazard Detection:** Real-time PIR motion detection (armed state) and Flame detection (24/7 active) with strobe LEDs and piezo siren.
* **Live Telemetry:** 200ms refresh rate on **SSD1306 128x64 OLED** (Soft-I2C) and 1s telemetry + interactive CLI over **USART1 (56000 baud)**.

---

## Development Milestones
- [x] **Milestone 1:** Bare-metal clock, SysTick, lock-free USART1 CLI & state machine
- [x] **Milestone 2:** ADC1 (LM35 + internal CPU temp), PIR & Flame sensor integration
- [x] **Milestone 3:** Software SPI MFRC522 RFID + Port D 2FA keypad & Silent SOS
- [x] **Milestone 4:** Software I2C SSD1306 OLED live dashboard & gas bar graph
- [x] **Milestone 5:** MQ-2 auto-calibration & L298N TIM2 PWM stepped fan control
- [ ] **Milestone 6:** Final hardware enclosure, stress testing & presentation prep

---

## Hardware Pinout

| Module | Module Pin | STM32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **MQ-2 Gas** | AO / VCC / GND | `PB1` / `5V` / `GND` | ADC1 Channel 9 (Auto-calibrated) |
| **LM35 Temp** | OUT / VCC / GND | `PC0` / `3.3V` / `GND` | ADC1 Channel 10 (`VREF+ = 1.8V`) |
| **PIR Sensor** | OUT / VCC / GND | `PA4` / `5V` / `GND` | Active HIGH motion trigger |
| **Flame Sensor** | DO / VCC / GND | `PA5` / `3.3V` / `GND` | Active HIGH fire trigger |
| **RFID MFRC522** | CS, SCK, MOSI, MISO, RST | `PE8`–`PE12` | **3.3V ONLY** (Soft-SPI) |
| **OLED SSD1306** | SCL / SDA | `PB6` / `PB7` | Soft-I2C (`0x78` / 7-bit `0x3C`) |
| **L298N Fan** | IN1 / IN2 / ENA | `PB2` / `PB3` / *Jumper ON* | External 7.5V–12V + **Common GND** |
| **2FA Keypad** | Keys 1–4 | `PD0`–`PD3` | `1111` (Arm/Disarm), `3333` (Silent SOS) |

---

## UART CLI Commands (56000 Baud)
* `STATUS` — Show current system state
* `TEMP` — Print LM35, CPU temp, Gas %, and Fan %
* `ARM` / `DISARM 1111` / `DISARM 3333` — Remote arming & disarming
* `CAL` — Reset MQ-2 clean-air baseline to 0%
* `FAN <0|45|75|100|AUTO>` — Manual fan test or return to auto gas mode

[System Architecture](hardware/system_architecture.md)
[Development Log](docs/DEVELOPMENT_LOG.md)
