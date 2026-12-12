# Project Development Log

## Week 1 — System Architecture & Bare-Metal Setup
* Configured STM32F10x clock, SysTick (1 ms), and lock-free USART1 CLI (56000 baud).
* Built core finite state machine (`DISARMED`, `ARMING`, `ARMED`, `ALARM_THIEF`, `ALARM_FIRE`).
* Verified live terminal feedback over PuTTY.

## Week 2 — Environmental & Intrusion Sensors
* Integrated LM35 temperature sensor (`PC0`, ADC1 Ch10) and internal CPU temperature sensor (Ch16) with `VREF+ = 1.8V` calibration.
* Connected PIR motion sensor (`PA4`) and Flame sensor (`PA5`) with strobe LEDs (`PORTC/D`) and piezo buzzer (`PE14`).

## Week 3 — 2FA Security & OLED Dashboard
* Implemented bit-banged Software SPI driver for MFRC522 RFID reader (`PE8–PE12`).
* Implemented bit-banged Software I2C driver for SSD1306 128x64 OLED display (`PB6/PB7`).
* Added Port D onboard 4-key PIN entry (`PD0–PD3`) with normal (`1111`) and silent duress/SOS (`3333`) modes.

## Week 4 — MQ-2 Gas Sensing & Stepped PWM Fan Control (V8.7)
* Resolved L298N power rail drop by supplying external 12V to VMS with common GND and ENA jumper enabled.
* Relocated MQ-2 analog output to `PB1` (ADC1 Ch9) and implemented dynamic clean-air baseline auto-calibration.
* Implemented TIM2 interrupt-driven stepped PWM fan control on `PB2/PB3` (0% / 45% / 75% / 100%) isolated strictly to gas density.
* Translated OLED dashboard and UART CLI completely to English and added live gas bar graph (`LVL`).

## Upcoming (Final Week)
* Complete full system stress testing and record demo video.
* Finalize circuit schematics (`hardware/`), project report, and presentation slides (`docs/final/`).
