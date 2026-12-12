#include "stm32f10x.h"
#include <stdbool.h>
#include <string.h>

// --- TERMINAL COLOR CODES ---
#define C_RED     "\033[1;31m"
#define C_GREEN   "\033[1;32m"
#define C_YELLOW  "\033[1;33m"
#define C_CYAN    "\033[1;36m"
#define C_RESET   "\033[0m"

// --- ADC REFERENCE VOLTAGE (EasyMx PRO v7 VREF+ = 1.8V) ---
#define ADC_VREF_MV  1800.0f

// --- RFID (MFRC522) SOFTWARE SPI PINS (PORTE/H: PE8 - PE12) ---
#define RFID_CS_LOW()    (GPIOE->BRR  = (1 << 8))
#define RFID_CS_HIGH()   (GPIOE->BSRR = (1 << 8))
#define RFID_SCK_LOW()   (GPIOE->BRR  = (1 << 9))
#define RFID_SCK_HIGH()  (GPIOE->BSRR = (1 << 9))
#define RFID_MOSI_LOW()  (GPIOE->BRR  = (1 << 10))
#define RFID_MOSI_HIGH() (GPIOE->BSRR = (1 << 10))
#define RFID_MISO_READ() ((GPIOE->IDR & (1 << 11)) != 0)
#define RFID_RST_LOW()   (GPIOE->BRR  = (1 << 12))
#define RFID_RST_HIGH()  (GPIOE->BSRR = (1 << 12))

// --- OLED (SSD1306) SOFTWARE I2C PINS (PB6=SCL, PB7=SDA) ---
#define OLED_ADDR        0x78  // 7-bit 0x3C << 1
#define I2C_SCL_HIGH()   (GPIOB->BSRR = (1 << 6))
#define I2C_SCL_LOW()    (GPIOB->BRR  = (1 << 6))
#define I2C_SDA_HIGH()   (GPIOB->BSRR = (1 << 7))
#define I2C_SDA_LOW()    (GPIOB->BRR  = (1 << 7))

// --- L298N MOTOR PINS (PB2=IN1 PWM, PB3=IN2 | ENA JUMPER ON) ---
#define MOTOR_IN1_HIGH() (GPIOB->BSRR = (1 << 2))
#define MOTOR_IN1_LOW()  (GPIOB->BRR  = (1 << 2))
#define MOTOR_IN2_HIGH() (GPIOB->BSRR = (1 << 3))
#define MOTOR_IN2_LOW()  (GPIOB->BRR  = (1 << 3))

// --- SYSTEM STATES ---
typedef enum {
    STATE_DISARMED = 0, STATE_ARMING, STATE_ARMED, STATE_ALARM_THIEF, STATE_ALARM_FIRE
} SystemState;

volatile SystemState current_state = STATE_DISARMED;

volatile uint32_t ms_ticks = 0;           
volatile uint32_t arming_countdown = 5000; 
volatile uint32_t strobe_timer = 0;       
volatile bool right_strobe_active = false; 

// --- TIMERS ---
volatile bool silent_sos_active = false;
uint32_t sos_timer = 0;
uint32_t sensor_oled_timer = 0;
uint32_t uart_print_timer = 0;
uint32_t rfid_cooldown_timer = 0;

// --- 2FA (RFID + ONBOARD KEYPAD: PD0=1, PD1=2, PD2=3, PD3=4) ---
volatile bool rfid_verified = false;
uint32_t rfid_auth_timer = 0;
char board_pin[5] = "";
uint8_t board_pin_idx = 0;
uint8_t old_key_state = 0;

// --- UART RX VARIABLES ---
#define RX_BUFFER_SIZE 64
char rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_index = 0;
volatile bool command_ready = false; 

// --- SENSOR, FAN & RFID VARIABLES ---
volatile uint16_t watch_adc_raw = 0; 
volatile float watch_voltage_mV = 0.0f;
volatile float watch_temp_C = 0.0f;
volatile uint16_t watch_cpu_adc_raw = 0;
volatile float watch_cpu_temp_C = 0.0f;
volatile uint16_t watch_gas_raw = 0;
volatile uint16_t gas_baseline = 4095;
volatile uint8_t watch_gas_pct = 0;
volatile uint8_t watch_fan_pct = 0;
volatile bool manual_fan_override = false;
volatile uint8_t rfid_version = 0x00;

// ==========================================================
// --- LOCK-FREE UART FUNCTIONS (NO stdio.h) ---
// ==========================================================
void UART_SendChar(char c) {
    uint32_t timeout = 50000;
    while (!(USART1->SR & USART_SR_TXE) && timeout--);
    USART1->DR = (c & 0xFF);
}

void UART_SendString(const char* str) {
    while (*str) UART_SendChar(*str++);
}

void UART_SendInt(int32_t val) {
    char buf[12];
    int i = 0;
    if (val < 0) { UART_SendChar('-'); val = -val; }
    if (val == 0) { UART_SendChar('0'); return; }
    while (val > 0 && i < 11) { buf[i++] = (char)('0' + (val % 10)); val /= 10; }
    while (i > 0) UART_SendChar(buf[--i]);
}

void UART_SendFloat2(float val) {
    if (val < 0.0f) { UART_SendChar('-'); val = -val; }
    int32_t scaled = (int32_t)(val * 100.0f + 0.5f);
    UART_SendInt(scaled / 100);
    UART_SendChar('.');
    int32_t frac = scaled % 100;
    if (frac < 10) UART_SendChar('0');
    UART_SendInt(frac);
}

void UART_SendHex8(uint8_t val) {
    const char hex[] = "0123456789ABCDEF";
    UART_SendString("0x");
    UART_SendChar(hex[(val >> 4) & 0x0F]);
    UART_SendChar(hex[val & 0x0F]);
}

// ==========================================================
// --- L298N MOTOR STEPPED PWM CONTROL (TIM2 -> PB2) ---
// ==========================================================
void Motor_SetSpeed(uint8_t percent) {
    if (percent > 100) percent = 100;
    watch_fan_pct = percent;
    if (percent == 0) {
        MOTOR_IN1_LOW();
        MOTOR_IN2_LOW();
    }
}

void Update_Fan_By_Gas(void) {
    if (manual_fan_override) return;

    // Fan runs ONLY based on MQ-2 gas density (NOT triggered by flame)
    if (watch_gas_pct >= 75) {
        Motor_SetSpeed(100);
    } else if (watch_gas_pct >= 50) {
        Motor_SetSpeed(75);
    } else if (watch_gas_pct >= 25) {
        Motor_SetSpeed(45);
    } else {
        Motor_SetSpeed(0);
    }
}

void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR &= ~TIM_SR_UIF;
        static uint8_t pwm_step = 0;

        if (watch_fan_pct == 0) {
            MOTOR_IN1_LOW();
            MOTOR_IN2_LOW();
        } else if (pwm_step < watch_fan_pct) {
            MOTOR_IN1_HIGH();
            MOTOR_IN2_LOW();
        } else {
            MOTOR_IN1_LOW();
            MOTOR_IN2_LOW();
        }

        pwm_step++;
        if (pwm_step >= 100) pwm_step = 0;
    }
}

// ==========================================================
// --- SOFTWARE I2C & SSD1306 128x64 OLED DRIVER ---
// ==========================================================
static void I2C_Delay(void) {
    for (volatile int i = 0; i < 20; i++);
}

static void I2C_Start(void) {
    I2C_SDA_HIGH(); I2C_SCL_HIGH(); I2C_Delay();
    I2C_SDA_LOW();  I2C_Delay();
    I2C_SCL_LOW();  I2C_Delay();
}

static void I2C_Stop(void) {
    I2C_SDA_LOW();  I2C_Delay();
    I2C_SCL_HIGH(); I2C_Delay();
    I2C_SDA_HIGH(); I2C_Delay();
}

static void I2C_WriteByte(uint8_t data) {
    for (int i = 7; i >= 0; i--) {
        if (data & (1 << i)) I2C_SDA_HIGH();
        else                 I2C_SDA_LOW();
        I2C_Delay();
        I2C_SCL_HIGH(); I2C_Delay();
        I2C_SCL_LOW();  I2C_Delay();
    }
    I2C_SDA_HIGH(); I2C_Delay();
    I2C_SCL_HIGH(); I2C_Delay();
    I2C_SCL_LOW();  I2C_Delay();
}

static void OLED_Cmd(uint8_t cmd) {
    I2C_Start();
    I2C_WriteByte(OLED_ADDR);
    I2C_WriteByte(0x00);
    I2C_WriteByte(cmd);
    I2C_Stop();
}

static void OLED_SetPos(uint8_t page, uint8_t col) {
    OLED_Cmd(0xB0 | (page & 0x07));
    OLED_Cmd(0x00 | (col & 0x0F));
    OLED_Cmd(0x10 | ((col >> 4) & 0x0F));
}

void OLED_Clear(void) {
    for (uint8_t p = 0; p < 8; p++) {
        OLED_SetPos(p, 0);
        I2C_Start();
        I2C_WriteByte(OLED_ADDR);
        I2C_WriteByte(0x40);
        for (uint8_t c = 0; c < 128; c++) I2C_WriteByte(0x00);
        I2C_Stop();
    }
}

void OLED_Init(void) {
    for (volatile int i = 0; i < 100000; i++);
    OLED_Cmd(0xAE);
    OLED_Cmd(0xD5); OLED_Cmd(0x80);
    OLED_Cmd(0xA8); OLED_Cmd(0x3F);
    OLED_Cmd(0xD3); OLED_Cmd(0x00);
    OLED_Cmd(0x40);
    OLED_Cmd(0x8D); OLED_Cmd(0x14);
    OLED_Cmd(0x20); OLED_Cmd(0x02);
    OLED_Cmd(0xA1);
    OLED_Cmd(0xC8);
    OLED_Cmd(0xDA); OLED_Cmd(0x12);
    OLED_Cmd(0x81); OLED_Cmd(0xCF);
    OLED_Cmd(0xD9); OLED_Cmd(0xF1);
    OLED_Cmd(0xDB); OLED_Cmd(0x40);
    OLED_Cmd(0xA4);
    OLED_Cmd(0xA6);
    OLED_Cmd(0xAF);
    OLED_Clear();
}

static void OLED_GetGlyph(char c, uint8_t out[5]) {
    memset(out, 0, 5);
    if (c >= 'a' && c <= 'z') c -= 32;
    switch (c) {
        case '0': out[0]=0x3E; out[1]=0x51; out[2]=0x49; out[3]=0x45; out[4]=0x3E; break;
        case '1': out[0]=0x00; out[1]=0x42; out[2]=0x7F; out[3]=0x40; out[4]=0x00; break;
        case '2': out[0]=0x42; out[1]=0x61; out[2]=0x51; out[3]=0x49; out[4]=0x46; break;
        case '3': out[0]=0x21; out[1]=0x41; out[2]=0x45; out[3]=0x4B; out[4]=0x31; break;
        case '4': out[0]=0x18; out[1]=0x14; out[2]=0x12; out[3]=0x7F; out[4]=0x10; break;
        case '5': out[0]=0x27; out[1]=0x45; out[2]=0x45; out[3]=0x45; out[4]=0x39; break;
        case '6': out[0]=0x3C; out[1]=0x4A; out[2]=0x49; out[3]=0x49; out[4]=0x30; break;
        case '7': out[0]=0x01; out[1]=0x71; out[2]=0x09; out[3]=0x05; out[4]=0x03; break;
        case '8': out[0]=0x36; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x36; break;
        case '9': out[0]=0x06; out[1]=0x49; out[2]=0x49; out[3]=0x29; out[4]=0x1E; break;
        case 'A': out[0]=0x7E; out[1]=0x11; out[2]=0x11; out[3]=0x11; out[4]=0x7E; break;
        case 'B': out[0]=0x7F; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x36; break;
        case 'C': out[0]=0x3E; out[1]=0x41; out[2]=0x41; out[3]=0x41; out[4]=0x22; break;
        case 'D': out[0]=0x7F; out[1]=0x41; out[2]=0x41; out[3]=0x22; out[4]=0x1C; break;
        case 'E': out[0]=0x7F; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x41; break;
        case 'F': out[0]=0x7F; out[1]=0x09; out[2]=0x09; out[3]=0x09; out[4]=0x01; break;
        case 'G': out[0]=0x3E; out[1]=0x41; out[2]=0x49; out[3]=0x49; out[4]=0x7A; break;
        case 'H': out[0]=0x7F; out[1]=0x08; out[2]=0x08; out[3]=0x08; out[4]=0x7F; break;
        case 'I': out[0]=0x00; out[1]=0x41; out[2]=0x7F; out[3]=0x41; out[4]=0x00; break;
        case 'J': out[0]=0x20; out[1]=0x40; out[2]=0x41; out[3]=0x3F; out[4]=0x01; break;
        case 'K': out[0]=0x7F; out[1]=0x08; out[2]=0x14; out[3]=0x22; out[4]=0x41; break;
        case 'L': out[0]=0x7F; out[1]=0x40; out[2]=0x40; out[3]=0x40; out[4]=0x40; break;
        case 'M': out[0]=0x7F; out[1]=0x02; out[2]=0x0C; out[3]=0x02; out[4]=0x7F; break;
        case 'N': out[0]=0x7F; out[1]=0x04; out[2]=0x08; out[3]=0x10; out[4]=0x7F; break;
        case 'O': out[0]=0x3E; out[1]=0x41; out[2]=0x41; out[3]=0x41; out[4]=0x3E; break;
        case 'P': out[0]=0x7F; out[1]=0x09; out[2]=0x09; out[3]=0x09; out[4]=0x06; break;
        case 'Q': out[0]=0x3E; out[1]=0x41; out[2]=0x51; out[3]=0x21; out[4]=0x5E; break;
        case 'R': out[0]=0x7F; out[1]=0x09; out[2]=0x19; out[3]=0x29; out[4]=0x46; break;
        case 'S': out[0]=0x46; out[1]=0x49; out[2]=0x49; out[3]=0x49; out[4]=0x31; break;
        case 'T': out[0]=0x01; out[1]=0x01; out[2]=0x7F; out[3]=0x01; out[4]=0x01; break;
        case 'U': out[0]=0x3F; out[1]=0x40; out[2]=0x40; out[3]=0x40; out[4]=0x3F; break;
        case 'V': out[0]=0x1F; out[1]=0x20; out[2]=0x40; out[3]=0x20; out[4]=0x1F; break;
        case 'W': out[0]=0x3F; out[1]=0x40; out[2]=0x38; out[3]=0x40; out[4]=0x3F; break;
        case 'X': out[0]=0x63; out[1]=0x14; out[2]=0x08; out[3]=0x14; out[4]=0x63; break;
        case 'Y': out[0]=0x07; out[1]=0x08; out[2]=0x70; out[3]=0x08; out[4]=0x07; break;
        case 'Z': out[0]=0x61; out[1]=0x51; out[2]=0x49; out[3]=0x45; out[4]=0x43; break;
        case ':': out[0]=0x00; out[1]=0x36; out[2]=0x36; out[3]=0x00; out[4]=0x00; break;
        case '.': out[0]=0x00; out[1]=0x60; out[2]=0x60; out[3]=0x00; out[4]=0x00; break;
        case '-': out[0]=0x08; out[1]=0x08; out[2]=0x08; out[3]=0x08; out[4]=0x08; break;
        case '!': out[0]=0x00; out[1]=0x00; out[2]=0x5F; out[3]=0x00; out[4]=0x00; break;
        case '=': out[0]=0x14; out[1]=0x14; out[2]=0x14; out[3]=0x14; out[4]=0x14; break;
        case '_': out[0]=0x40; out[1]=0x40; out[2]=0x40; out[3]=0x40; out[4]=0x40; break;
        case '%': out[0]=0x23; out[1]=0x13; out[2]=0x08; out[3]=0x64; out[4]=0x62; break;
        case '#': out[0]=0x7F; out[1]=0x7F; out[2]=0x7F; out[3]=0x7F; out[4]=0x7F; break;
        default: break;
    }
}

void OLED_DrawString(uint8_t page, uint8_t col, const char* str) {
    OLED_SetPos(page, col);
    I2C_Start();
    I2C_WriteByte(OLED_ADDR);
    I2C_WriteByte(0x40);
    while (*str) {
        uint8_t g[5];
        OLED_GetGlyph(*str++, g);
        for (int i = 0; i < 5; i++) I2C_WriteByte(g[i]);
        I2C_WriteByte(0x00);
    }
    I2C_Stop();
}

static void Format_Temp_Line(char* dst, const char* label, float val) {
    int idx = 0;
    while (*label) dst[idx++] = *label++;
    if (val < 0.0f) { dst[idx++] = '-'; val = -val; }
    int32_t scaled = (int32_t)(val * 10.0f + 0.5f);
    int32_t whole = scaled / 10;
    int32_t frac  = scaled % 10;
    if (whole >= 100) dst[idx++] = (char)('0' + (whole / 100) % 10);
    if (whole >= 10)  dst[idx++] = (char)('0' + (whole / 10) % 10);
    dst[idx++] = (char)('0' + (whole % 10));
    dst[idx++] = '.';
    dst[idx++] = (char)('0' + frac);
    dst[idx++] = ' ';
    dst[idx++] = 'C';
    while (idx < 18) dst[idx++] = ' ';
    dst[18] = '\0';
}

static void Format_Gas_Fan_Line(char* dst, uint8_t gas_pct, uint8_t fan_pct) {
    int idx = 0;
    const char* s1 = "GAS:%";
    while (*s1) dst[idx++] = *s1++;
    if (gas_pct >= 100) dst[idx++] = '1';
    if (gas_pct >= 10)  dst[idx++] = (char)('0' + (gas_pct / 10) % 10);
    dst[idx++] = (char)('0' + (gas_pct % 10));

    const char* s2 = " FAN:%";
    while (*s2) dst[idx++] = *s2++;
    if (fan_pct >= 100) dst[idx++] = '1';
    if (fan_pct >= 10)  dst[idx++] = (char)('0' + (fan_pct / 10) % 10);
    dst[idx++] = (char)('0' + (fan_pct % 10));

    while (idx < 18) dst[idx++] = ' ';
    dst[18] = '\0';
}

static void Format_Gas_Bar(char* dst, uint8_t gas_pct) {
    int idx = 0;
    const char* s = "LVL :";
    while (*s) dst[idx++] = *s++;
    uint8_t bars = (uint8_t)((gas_pct + 5) / 10); // 0..10
    for (uint8_t i = 0; i < 10; i++) {
        dst[idx++] = (i < bars) ? '#' : '-';
    }
    while (idx < 18) dst[idx++] = ' ';
    dst[18] = '\0';
}

void OLED_UpdateDashboard(void) {
    char line[20];
    const uint8_t X_START = 10;

    // Row 0: Header
    OLED_DrawString(0, X_START, "= SECURITY V8.7 =");

    // Row 1: System / Alarm Status
    if (current_state == STATE_DISARMED)        OLED_DrawString(1, X_START, "STAT: DISARMED    ");
    else if (current_state == STATE_ARMING)     OLED_DrawString(1, X_START, "STAT: ARMING...   ");
    else if (current_state == STATE_ARMED)      OLED_DrawString(1, X_START, "STAT: ARMED       ");
    else if (current_state == STATE_ALARM_THIEF)OLED_DrawString(1, X_START, "ALARM: INTRUDER!  ");
    else if (current_state == STATE_ALARM_FIRE) OLED_DrawString(1, X_START, "ALARM: FIRE!      ");

    // Row 2 & 3: Temperatures
    Format_Temp_Line(line, "TEMP: ", watch_temp_C);
    OLED_DrawString(2, X_START, line);

    Format_Temp_Line(line, "CPU : ", watch_cpu_temp_C);
    OLED_DrawString(3, X_START, line);

    // Row 4 & 5: Live Gas + Fan Speed (%) & Bar Graph
    Format_Gas_Fan_Line(line, watch_gas_pct, watch_fan_pct);
    OLED_DrawString(4, X_START, line);

    Format_Gas_Bar(line, watch_gas_pct);
    OLED_DrawString(5, X_START, line);

    // Row 7: 2FA / PIN Status
    if (rfid_verified) {
        int i = 0;
        const char* p = "PIN : ";
        while (*p) line[i++] = *p++;
        for (int k = 0; k < 4; k++) {
            line[i++] = (k < board_pin_idx) ? board_pin[k] : '_';
        }
        while (i < 18) line[i++] = ' ';
        line[18] = '\0';
        OLED_DrawString(7, X_START, line);
    } else {
        OLED_DrawString(7, X_START, "2FA : SWIPE RFID  ");
    }
}

// ==========================================================
// --- BUZZER BEEP FUNCTIONS (PE14 PIEZO) ---
// ==========================================================
void Buzzer_Beep(uint16_t duration_ms) {
    uint32_t start = ms_ticks;
    while ((ms_ticks - start) < duration_ms) {
        GPIOE->BSRR = (1 << 14);
        for (volatile int i = 0; i < 1200; i++);
        GPIOE->BRR  = (1 << 14);
        for (volatile int i = 0; i < 1200; i++);
    }
    GPIOE->BRR = (1 << 14);
}

void Buzzer_DoubleBeep(void) {
    Buzzer_Beep(80);
    uint32_t pause = ms_ticks;
    while ((ms_ticks - pause) < 80);
    Buzzer_Beep(80);
}

// ==========================================================
// --- SOFTWARE SPI & MFRC522 (RFID) DRIVER (PE8-PE12) ---
// ==========================================================
static void SoftSPI_Delay(void) {
    for (volatile int i = 0; i < 15; i++);
}

uint8_t SoftSPI_Transfer(uint8_t data) {
    uint8_t rx = 0;
    for (int i = 7; i >= 0; i--) {
        if (data & (1 << i)) RFID_MOSI_HIGH();
        else                 RFID_MOSI_LOW();
        
        SoftSPI_Delay();
        RFID_SCK_HIGH();
        SoftSPI_Delay();
        
        if (RFID_MISO_READ()) rx |= (1 << i);
        
        RFID_SCK_LOW();
    }
    return rx;
}

void MFRC522_WriteReg(uint8_t reg, uint8_t val) {
    RFID_CS_LOW();
    SoftSPI_Transfer((reg << 1) & 0x7E);
    SoftSPI_Transfer(val);
    RFID_CS_HIGH();
}

uint8_t MFRC522_ReadReg(uint8_t reg) {
    uint8_t val;
    RFID_CS_LOW();
    SoftSPI_Transfer(((reg << 1) & 0x7E) | 0x80);
    val = SoftSPI_Transfer(0x00);
    RFID_CS_HIGH();
    return val;
}

void MFRC522_Init(void) {
    RFID_CS_HIGH();
    RFID_SCK_LOW();
    RFID_RST_LOW();
    for (volatile int i = 0; i < 50000; i++);
    RFID_RST_HIGH();
    for (volatile int i = 0; i < 50000; i++);

    MFRC522_WriteReg(0x01, 0x0F);
    for (volatile int i = 0; i < 50000; i++);

    MFRC522_WriteReg(0x2A, 0x8D);
    MFRC522_WriteReg(0x2B, 0x3E);
    MFRC522_WriteReg(0x2D, 30);
    MFRC522_WriteReg(0x2C, 0);
    MFRC522_WriteReg(0x15, 0x40);
    MFRC522_WriteReg(0x11, 0x3D);

    uint8_t temp = MFRC522_ReadReg(0x14);
    if (!(temp & 0x03)) {
        MFRC522_WriteReg(0x14, temp | 0x03);
    }
    rfid_version = MFRC522_ReadReg(0x37);
}

bool MFRC522_CheckCard(void) {
    MFRC522_WriteReg(0x01, 0x00);
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);
    MFRC522_WriteReg(0x09, 0x26);
    MFRC522_WriteReg(0x0D, 0x07);
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x87);

    uint16_t timeout = 1000;
    uint8_t irq = 0;
    while (timeout--) {
        irq = MFRC522_ReadReg(0x04);
        if (irq & 0x30) break;
    }

    MFRC522_WriteReg(0x0D, 0x00);

    if (timeout == 0) return false;
    if (MFRC522_ReadReg(0x06) & 0x1B) return false;
    if (MFRC522_ReadReg(0x0A) >= 2) return true;
    return false;
}

void Toggle_System_Arm_Disarm(const char* source) {
    if (current_state == STATE_DISARMED) {
        current_state = STATE_ARMING;
        arming_countdown = 5000;
        silent_sos_active = false;
        UART_SendString(C_YELLOW "\r\n[");
        UART_SendString(source);
        UART_SendString("] Arming system (5s countdown)...\r\n> " C_RESET);
    } else {
        current_state = STATE_DISARMED;
        silent_sos_active = false;
        manual_fan_override = false;
        Motor_SetSpeed(0);
        GPIOC->BRR = 0xFFFE;
        GPIOD->BRR = 0xFFF0; // Only LEDs PD4-PD15 (keep PD0-PD3 pull-down intact)
        GPIOE->BRR = (1 << 14);
        UART_SendString(C_GREEN "\r\n[");
        UART_SendString(source);
        UART_SendString("] System & Fan DISARMED.\r\n> " C_RESET);
    }
    OLED_UpdateDashboard();
}

// ==========================================================
// --- 2FA ONBOARD KEYPAD (PD0=1, PD1=2, PD2=3, PD3=4) ---
// ==========================================================
uint8_t Read_Keypad_Mask(void) {
    uint8_t mask = 0;
    if (GPIOD->IDR & (1 << 0)) mask |= (1 << 0); // PD0 -> 1
    if (GPIOD->IDR & (1 << 1)) mask |= (1 << 1); // PD1 -> 2
    if (GPIOD->IDR & (1 << 2)) mask |= (1 << 2); // PD2 -> 3
    if (GPIOD->IDR & (1 << 3)) mask |= (1 << 3); // PD3 -> 4
    return mask;
}

void Check_Board_Keypad(void) {
    if (rfid_verified && (ms_ticks - rfid_auth_timer >= 15000)) {
        rfid_verified = false;
        board_pin_idx = 0;
        board_pin[0] = '\0';
        UART_SendString(C_RED "\r\n[2FA] PIN timeout! Please swipe RFID card again.\r\n> " C_RESET);
        OLED_UpdateDashboard();
    }

    uint8_t current_keys = Read_Keypad_Mask();
    uint8_t pressed = current_keys & (~old_key_state);

    if (pressed) {
        for (volatile int i = 0; i < 2000; i++);
        if (Read_Keypad_Mask() & pressed) {
            if (!rfid_verified) {
                Buzzer_Beep(200);
                UART_SendString(C_RED "\r\n[2FA WARN] Swipe your RFID card first!\r\n> " C_RESET);
                old_key_state = current_keys;
                return;
            }

            char digit = 0;
            if (pressed & (1 << 0))      digit = '1'; // PD0
            else if (pressed & (1 << 1)) digit = '2'; // PD1
            else if (pressed & (1 << 2)) digit = '3'; // PD2
            else if (pressed & (1 << 3)) digit = '4'; // PD3

            if (digit != 0 && board_pin_idx < 4) {
                Buzzer_Beep(40);
                board_pin[board_pin_idx++] = digit;
                board_pin[board_pin_idx] = '\0';
                rfid_auth_timer = ms_ticks;

                UART_SendString(C_YELLOW "\r\n[2FA PIN] Entered: ");
                UART_SendString(board_pin);
                UART_SendString(" (");
                UART_SendInt(board_pin_idx);
                UART_SendString("/4)\r\n> " C_RESET);
                OLED_UpdateDashboard();

                if (board_pin_idx == 4) {
                    if (strcmp(board_pin, "1111") == 0) { // PD0 x4 -> Normal
                        rfid_verified = false;
                        Buzzer_DoubleBeep();
                        Toggle_System_Arm_Disarm("2FA: RFID+PIN");
                    }
                    else if (strcmp(board_pin, "3333") == 0) { // PD2 x4 -> Hostage (Silent SOS)
                        rfid_verified = false;
                        current_state = STATE_DISARMED;
                        silent_sos_active = true;
                        sos_timer = ms_ticks;
                        manual_fan_override = false;
                        Motor_SetSpeed(0);
                        GPIOC->BRR = 0xFFFE; GPIOD->BRR = 0xFFF0; GPIOE->BRR = (1 << 14);
                        Buzzer_DoubleBeep();
                        UART_SendString(C_GREEN "\r\n[2FA: RFID+PIN] System DISARMED.\r\n> " C_RESET);
                    }
                    else {
                        Buzzer_Beep(300);
                        UART_SendString(C_RED "\r\n[2FA ERROR] Invalid PIN! Try again.\r\n> " C_RESET);
                    }
                    board_pin_idx = 0;
                    board_pin[0] = '\0';
                    OLED_UpdateDashboard();
                }
            }
        }
    }
    old_key_state = current_keys;
}

uint16_t ADC_Read_Avg(uint8_t channel) {
    ADC1->SQR3 = channel;
    for (volatile int i = 0; i < 300; i++);

    ADC1->CR2 |= (1 << 22);
    uint32_t to = 50000;
    while (!(ADC1->SR & (1 << 1)) && to--);
    (void)ADC1->DR;

    uint32_t sum = 0;
    for (int s = 0; s < 32; s++) {
        ADC1->CR2 |= (1 << 22);
        to = 50000;
        while (!(ADC1->SR & (1 << 1)) && to--);
        sum += ADC1->DR;
    }
    return (uint16_t)(sum / 32);
}

void Calibrate_Gas_Baseline(void) {
    gas_baseline = ADC_Read_Avg(9); // PB1 -> ADC1 Ch 9
    watch_gas_pct = 0;
    Update_Fan_By_Gas();
}

void Init_System(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN | 
                    RCC_APB2ENR_IOPDEN | RCC_APB2ENR_IOPEEN | 
                    RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN | RCC_APB2ENR_ADC1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    SysTick_Config(SystemCoreClock / 1000);

    // Release PB3 & PB4 from JTAG (keep SWD active)
    AFIO->MAPR = (AFIO->MAPR & ~(7UL << 24)) | (2UL << 24);

    // USART1 (PA9 TX, PA10 RX) - 56000 Baud
    GPIOA->CRH = (GPIOA->CRH & 0xFFFFF00F) | 0x000004B0; 
    USART1->BRR = SystemCoreClock / 56000; 
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);

    // PA0(Btn), PA4(PIR), PA5(Flame) -> Input Pull-Down (0x8)
    GPIOA->CRL = (GPIOA->CRL & 0xFF00FFF0) | 0x00880008; 
    GPIOA->ODR &= ~( (1<<0) | (1<<4) | (1<<5) ); 

    // PB1(MQ-2 AO) -> Analog Input (0x0)
    // PB2(IN1 PWM), PB3(IN2) -> Output 50MHz Push-Pull (0x3)
    // PB6(OLED SCL), PB7(OLED SDA) -> Output 50MHz Open-Drain (0x7)
    GPIOB->CRL = (GPIOB->CRL & 0x00FF000F) | 0x77003300;
    GPIOB->ODR &= ~( (1<<2) | (1<<3) );
    GPIOB->ODR |=  ( (1<<6) | (1<<7) );

    // PC0(LM35) -> Analog (0x0) | PC1-PC15 -> Output (LED)
    GPIOC->CRL = 0x33333330; 
    GPIOC->CRH = 0x33333333;
    
    // PORT D: PD0-PD3 -> Input Pull-Down (0x8, Keypad 1-4) | PD4-PD15 -> Output (LED)
    GPIOD->CRL = 0x33338888; 
    GPIOD->CRH = 0x33333333;

    // PORT E: PE8(CS), PE9(SCK), PE10(MOSI), PE12(RST), PE14(Buzzer) -> Output (0x3) | PE11(MISO) -> Input (0x4)
    GPIOE->CRH = (GPIOE->CRH & 0xF0F00000) | 0x03034333;

    GPIOC->BRR = 0xFFFE; GPIOD->BRR = 0xFFFF; GPIOE->BRR = (1<<14); 
    Motor_SetSpeed(0);

    // TIM2 -> 10 kHz interrupt (100 steps = 100 Hz PWM on PB2)
    TIM2->PSC = 71;
    TIM2->ARR = 99;
    TIM2->DIER |= TIM_DIER_UIE;
    TIM2->CR1  |= TIM_CR1_CEN;
    NVIC_EnableIRQ(TIM2_IRQn);

    // ADC1 (Ch 9: PB1 MQ-2, Ch 10: PC0 LM35, Ch 16: CPU)
    ADC1->CR2 |= (1 << 0); 
    for(volatile int i=0; i<10000; i++); 
    ADC1->CR2 |= (1 << 2); 
    uint32_t cal_to = 100000;
    while((ADC1->CR2 & (1 << 2)) && cal_to--); 
    ADC1->CR2 |= (1 << 23) | (7 << 17) | (1 << 20); 

    ADC1->SMPR2 |= (7 << 27); // Ch 9  (PB1 - MQ-2)
    ADC1->SMPR1 |= (7 << 0);  // Ch 10 (PC0 - LM35)
    ADC1->SMPR1 |= (7 << 18); // Ch 16 (CPU)

    // Init OLED, RFID & Gas Baseline
    OLED_Init();
    MFRC522_Init();
    Calibrate_Gas_Baseline();
}

void Update_Sensors_Data(void) {
    static bool filter_ready = false;

    watch_adc_raw = ADC_Read_Avg(10);
    watch_voltage_mV = (watch_adc_raw * ADC_VREF_MV) / 4095.0f;
    float instant_temp = watch_voltage_mV / 10.0f;

    watch_cpu_adc_raw = ADC_Read_Avg(16);
    float cpu_voltage_mV = (watch_cpu_adc_raw * ADC_VREF_MV) / 4095.0f;
    float instant_cpu = ((1430.0f - cpu_voltage_mV) / 4.3f) + 25.0f;

    // MQ-2 (PB1 - Ch 9): Auto-track clean air baseline as sensor warms up
    watch_gas_raw = ADC_Read_Avg(9);
    if (watch_gas_raw < gas_baseline) {
        gas_baseline = watch_gas_raw;
    }

    int32_t diff = (int32_t)watch_gas_raw - (int32_t)gas_baseline;
    if (diff < 15) diff = 0;
    else           diff -= 15;

    int32_t span = 4095 - (int32_t)gas_baseline;
    if (span > 500) span = 500;
    if (span < 80)  span = 80;

    int32_t calc_gas = (diff * 100L) / span;
    uint8_t instant_gas = (calc_gas > 100) ? 100 : (uint8_t)calc_gas;

    if (!filter_ready) {
        watch_temp_C = instant_temp;
        watch_cpu_temp_C = instant_cpu;
        watch_gas_pct = instant_gas;
        filter_ready = true;
    } else {
        watch_temp_C     = (watch_temp_C * 0.80f) + (instant_temp * 0.20f);
        watch_cpu_temp_C = (watch_cpu_temp_C * 0.80f) + (instant_cpu * 0.20f);
        watch_gas_pct    = (uint8_t)((watch_gas_pct + instant_gas) / 2);
    }

    Update_Fan_By_Gas();
}

void USART1_IRQHandler(void) {
    if (USART1->SR & USART_SR_RXNE) {
        char c = USART1->DR;
        if (c == '\r') {
            rx_buffer[rx_index] = '\0';
            command_ready = true;
            UART_SendString("\r\n");
        } else if (c == 0x08 || c == 0x7F) { 
            if (rx_index > 0) { rx_index--; UART_SendString("\b \b"); }
        } else if (rx_index < RX_BUFFER_SIZE - 1) {
            rx_buffer[rx_index++] = c;
            UART_SendChar(c);
        }
    }
}

void SysTick_Handler(void) {
    ms_ticks++;
    if (ms_ticks % 1000 == 0) GPIOD->ODR ^= (1<<15); 
    
    if (current_state == STATE_ARMING && (ms_ticks % 1000 == 0)) {
        if (arming_countdown >= 1000) arming_countdown -= 1000;
    }
    if (current_state == STATE_ALARM_THIEF) {
        if (ms_ticks - strobe_timer >= 100) { 
            strobe_timer = ms_ticks;
            right_strobe_active = !right_strobe_active;
            if (right_strobe_active) {
                GPIOC->BSRR = 0xFFFE; GPIOD->BRR = 0xFFF0; GPIOE->BSRR = (1<<14);          
            } else {
                GPIOC->BRR = 0xFFFE; GPIOD->BSRR = 0xFFF0; GPIOE->BRR = (1<<14);    
            }
        }
    } else if (current_state == STATE_ALARM_FIRE) {
        if (ms_ticks - strobe_timer >= 50) { 
            strobe_timer = ms_ticks;
            static bool fire_tog = false; fire_tog = !fire_tog;
            if (fire_tog) {
                GPIOC->BSRR = 0xFFFE; GPIOD->BSRR = 0xFFF0; GPIOE->BSRR = (1<<14); 
            } else {
                GPIOC->BRR = 0xFFFE; GPIOD->BRR = 0xFFF0; GPIOE->BRR = (1<<14); 
            }
        }
    }
}

bool read_button(void) {
    if ((GPIOA->IDR & (1<<0))) {
        for(volatile int i=0; i<1000; i++); 
        if ((GPIOA->IDR & (1<<0))) return true;
    }
    return false;
}

int main(void) {
    Init_System();
    Update_Sensors_Data();
    OLED_UpdateDashboard();

    UART_SendString(C_CYAN "\r\n==============================================\r\n"
                           "  SMART SECURITY SYSTEM V8.7 (2FA + AUTO FAN)\r\n"
                           "==============================================\r\n"
                           "Keypad : PD0=1 | PD1=2 | PD2=3 | PD3=4\r\n"
                           "PINs   : 1111 (PD0 x4: Arm/Disarm) | 3333 (PD2 x4: Silent SOS)\r\n"
                           "Cmds   : STATUS | TEMP | ARM | DISARM <PIN> | CAL | FAN <0/45/75/100/AUTO>\r\n> " C_RESET);
    bool old_btn_state = false;

    while (1) {
        // 1. RFID CARD SCAN
        if (ms_ticks - rfid_cooldown_timer >= 2000) {
            if (MFRC522_CheckCard()) {
                rfid_cooldown_timer = ms_ticks;
                rfid_verified = true;
                rfid_auth_timer = ms_ticks;
                board_pin_idx = 0;
                board_pin[0] = '\0';
                Buzzer_DoubleBeep();
                OLED_UpdateDashboard();

                if (current_state == STATE_DISARMED) {
                    UART_SendString(C_YELLOW "\r\n[RFID OK] Enter PIN (1111) within 15s to ARM system...\r\n> " C_RESET);
                } else {
                    UART_SendString(C_YELLOW "\r\n[RFID OK] Enter PIN within 15s to DISARM system...\r\n> " C_RESET);
                }
            }
        }

        // 2. ONBOARD 4-KEY PIN ENTRY (PD0=1, PD1=2, PD2=3, PD3=4)
        Check_Board_Keypad();

        // 3. PA0 MANUAL OVERRIDE BUTTON
        bool new_btn = read_button();
        if (new_btn && !old_btn_state) {
            Toggle_System_Arm_Disarm("BTN PA0");
        }
        old_btn_state = new_btn;

        // 4. 200 MS SENSOR READ + LIVE OLED REFRESH
        if (ms_ticks - sensor_oled_timer >= 200) {
            sensor_oled_timer = ms_ticks;
            Update_Sensors_Data();
            OLED_UpdateDashboard();
        }

        // 5. 1 SECOND LIVE TELEMETRY ON PUTTY
        if (ms_ticks - uart_print_timer >= 1000) {
            uart_print_timer = ms_ticks;
            rfid_version = MFRC522_ReadReg(0x37);
            UART_SendString(C_CYAN "\r\n[LIVE] TEMP: ");
            UART_SendFloat2(watch_temp_C);
            UART_SendString(" C | GAS: %");
            UART_SendInt(watch_gas_pct);
            UART_SendString(" (ADC:");
            UART_SendInt(watch_gas_raw);
            UART_SendString("/BASE:");
            UART_SendInt(gas_baseline);
            UART_SendString(") | FAN: %");
            UART_SendInt(watch_fan_pct);
            UART_SendString(" | RFID: ");
            UART_SendHex8(rfid_version);
            UART_SendString("\r\n> " C_RESET);
        }

        // 6. DURESS / SILENT SOS BEACON
        if (silent_sos_active && (ms_ticks - sos_timer >= 3000)) {
            sos_timer = ms_ticks;
            UART_SendString(C_RED "\r\n[SILENT SOS] DURESS ALERT! LOCATION: LAB - DISPATCHING UNITS!\r\n> " C_RESET);
        }
        
        // 7. FIRE DETECTION (FLAME - PA5) -> ALARM ONLY (NO FAN)
        if (GPIOA->IDR & (1<<5)) {
            if (current_state != STATE_ALARM_FIRE) {
                current_state = STATE_ALARM_FIRE;
                silent_sos_active = false;
                UART_SendString(C_RED "\r\n[EMERGENCY] FIRE DETECTED!\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
        }
        // 8. INTRUSION DETECTION (PIR - PA4)
        else if (current_state == STATE_ARMED && (GPIOA->IDR & (1<<4))) {
            if (current_state != STATE_ALARM_THIEF) {
                current_state = STATE_ALARM_THIEF;
                UART_SendString(C_RED "\r\n[ALARM] INTRUSION DETECTED - MOTION TRIGGERED!\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
        }
        
        if (current_state == STATE_ARMING && arming_countdown == 0) {
            current_state = STATE_ARMED;
            UART_SendString(C_GREEN "\r\n[INFO] System is now ARMED.\r\n> " C_RESET);
            OLED_UpdateDashboard();
        }
        
        // 9. TERMINAL COMMANDS
        if (command_ready) {
            if (strncmp(rx_buffer, "CAL", 3) == 0) {
                Calibrate_Gas_Baseline();
                UART_SendString(C_GREEN "[CAL] Clean air baseline reset! New BASE: ");
                UART_SendInt(gas_baseline);
                UART_SendString("\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "STATUS", 6) == 0) {
                UART_SendString(C_CYAN "[STATUS] System: ");
                if (current_state == STATE_DISARMED)        UART_SendString("DISARMED");
                else if (current_state == STATE_ARMED)      UART_SendString("ARMED");
                else if (current_state == STATE_ARMING)     UART_SendString("ARMING");
                else if (current_state == STATE_ALARM_FIRE) UART_SendString("FIRE ALARM");
                else                                        UART_SendString("INTRUDER ALARM");
                UART_SendString("\r\n> " C_RESET);
            }
            else if (strncmp(rx_buffer, "TEMP", 4) == 0) {
                UART_SendString(C_CYAN "[SENSORS] TEMP: ");
                UART_SendFloat2(watch_temp_C);
                UART_SendString(" C | CPU: ");
                UART_SendFloat2(watch_cpu_temp_C);
                UART_SendString(" C | GAS: %");
                UART_SendInt(watch_gas_pct);
                UART_SendString(" | FAN: %");
                UART_SendInt(watch_fan_pct);
                UART_SendString("\r\n> " C_RESET);
            }
            else if (strncmp(rx_buffer, "FAN 100", 7) == 0) {
                manual_fan_override = true;
                Motor_SetSpeed(100);
                UART_SendString(C_YELLOW "[FAN] Manual override: 100%.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "FAN 75", 6) == 0) {
                manual_fan_override = true;
                Motor_SetSpeed(75);
                UART_SendString(C_YELLOW "[FAN] Manual override: 75%.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "FAN 45", 6) == 0) {
                manual_fan_override = true;
                Motor_SetSpeed(45);
                UART_SendString(C_YELLOW "[FAN] Manual override: 45%.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "FAN 0", 5) == 0) {
                manual_fan_override = true;
                Motor_SetSpeed(0);
                UART_SendString(C_GREEN "[FAN] Manual override: OFF.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "FAN AUTO", 8) == 0) {
                manual_fan_override = false;
                Update_Fan_By_Gas();
                UART_SendString(C_GREEN "[FAN] Switched back to AUTO gas mode.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "ARM", 3) == 0) {
                if (current_state == STATE_DISARMED) {
                    current_state = STATE_ARMING; arming_countdown = 5000;
                    silent_sos_active = false;
                    UART_SendString(C_YELLOW "[INFO] Arming system. Leave area within 5 seconds.\r\n> " C_RESET);
                    OLED_UpdateDashboard();
                }
            }
            else if (strncmp(rx_buffer, "DISARM 1111", 11) == 0) {
                current_state = STATE_DISARMED;
                silent_sos_active = false;
                manual_fan_override = false;
                Motor_SetSpeed(0);
                GPIOC->BRR = 0xFFFE; GPIOD->BRR = 0xFFF0; GPIOE->BRR = (1<<14); 
                UART_SendString(C_GREEN "[INFO] Valid PIN. System & Fan DISARMED.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "DISARM 3333", 11) == 0) {
                current_state = STATE_DISARMED; 
                silent_sos_active = true; 
                sos_timer = ms_ticks;
                manual_fan_override = false;
                Motor_SetSpeed(0);
                GPIOC->BRR = 0xFFFE; GPIOD->BRR = 0xFFF0; GPIOE->BRR = (1<<14); 
                UART_SendString(C_GREEN "[INFO] Valid PIN. System DISARMED.\r\n> " C_RESET);
                OLED_UpdateDashboard();
            }
            else if (strncmp(rx_buffer, "DISARM", 6) == 0) {
                UART_SendString(C_RED "[ERROR] Invalid or missing PIN!\r\n> " C_RESET);
            }
            
            rx_index = 0; rx_buffer[0] = '\0'; command_ready = false;
        }
    }
}
