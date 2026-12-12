# System Architecture & Hardware Overview (V8.7)

This document outlines the hardware interconnection architecture and the bare-metal finite state machine (FSM) of the **STM32F10x Smart Security & Gas Ventilation System**.

---

## 1. Hardware Block Diagram

```mermaid
graph LR
    subgraph SENSORS ["Environmental & Security Inputs"]
        MQ2["MQ-2 Gas Sensor<br/>(5V Powered)"]
        LM35["LM35 Temp Sensor<br/>(3.3V / 5V)"]
        PIR["PIR Motion Sensor<br/>(5V Powered)"]
        FLAME["Flame Sensor<br/>(3.3V / 5V)"]
        RFID["MFRC522 RFID<br/>(3.3V ONLY)"]
        KEYS["Onboard Keypad<br/>PD0-PD3 + PA0"]
    end

    subgraph MCU ["STM32F10x (EasyMx PRO v7 | VREF+ = 1.8V)"]
        ADC["ADC1 (12-bit)<br/>Ch9, Ch10, Ch16(CPU)"]
        GPIO_IN["GPIO Inputs<br/>Pull-Down"]
        SPI["Software SPI<br/>PE8 - PE12"]
        I2C["Software I2C<br/>PB6(SCL), PB7(SDA)"]
        TIM2["TIM2 Interrupt<br/>100Hz Stepped PWM"]
        UART["USART1 CLI<br/>PA9/PA10 (56000 Baud)"]
        GPIO_OUT["GPIO Outputs<br/>Alarm & Indicators"]
    end

    subgraph ACTUATORS ["Outputs, Telemetry & Power"]
        OLED["SSD1306 OLED<br/>128x64 (200ms Refresh)"]
        L298N["L298N Driver<br/>(12V Ext + Common GND)"]
        FAN["DC Exhaust Fan<br/>(0/45/75/100%)"]
        BUZZ["Piezo Buzzer (PE14)<br/>& Strobe LEDs (PC/PD)"]
        PC["PuTTY Terminal<br/>(USB UART A)"]
    end

    MQ2 -- "AO -> PB1" --> ADC
    LM35 -- "OUT -> PC0" --> ADC
    PIR -- "OUT -> PA4" --> GPIO_IN
    FLAME -- "DO -> PA5" --> GPIO_IN
    KEYS -- "PD0-PD3, PA0" --> GPIO_IN
    RFID <--> SPI

    I2C -- "0x78" --> OLED
    TIM2 -- "PB2(IN1), PB3(IN2)<br/>ENA Jumper ON" --> L298N
    L298N --> FAN
    GPIO_OUT --> BUZZ
    UART <--> PC
```

---

## 2. System Finite State Machine (FSM)

```mermaid
stateDiagram-v2
    [*] --> DISARMED

    DISARMED --> ARMING : RFID + PIN (1111) / PA0 / UART ARM
    ARMING --> ARMED : 5s Countdown Complete
    ARMING --> DISARMED : RFID + PIN (1111) / PA0 / UART DISARM

    ARMED --> ALARM_THIEF : PIR Motion (PA4 HIGH)
    ARMED --> DISARMED : RFID + PIN (1111) / PA0
    ARMED --> DISARMED : RFID + PIN (3333) [Activates Silent SOS]

    DISARMED --> ALARM_FIRE : Flame Detected (PA5 HIGH)
    ARMING --> ALARM_FIRE : Flame Detected (PA5 HIGH)
    ARMED --> ALARM_FIRE : Flame Detected (PA5 HIGH)
    ALARM_THIEF --> ALARM_FIRE : Flame Detected (PA5 HIGH)

    ALARM_THIEF --> DISARMED : Valid PIN (1111 / 3333) or PA0
    ALARM_FIRE --> DISARMED : Valid PIN (1111 / 3333) or PA0
```

---

## 3. Independent Subsystems
* **Gas Ventilation Loop (Always Active):** Runs independently of the security state machine. Reads MQ-2 on `PB1` every 200 ms, tracks clean-air baseline automatically, and adjusts `TIM2` PWM fan speed (`0%` → `45%` → `75%` → `100%`). Flame detection does **not** trigger the fan.
* **Heartbeat Indicator:** `PD15` toggles every 1000 ms via `SysTick_Handler` to confirm real-time firmware execution.
* **Duress / Silent SOS:** Entering `3333` (`PD2` x4) or `DISARM 3333` disarms audible/visual alarms normally while transmitting silent emergency alerts over `USART1` every 3 seconds.
