/* 
 * File:   main.c
 * Author: geoff
 *
 * Created on March 9, 2025, 7:35 PM
 */

#pragma config FEXTOSC = OFF    // External Oscillator Mode Selection bits (EC (external clock) 16 MHz and above)
#pragma config RSTOSC = HFINTOSC_1MHZ  // Power-up Default Value for COSC bits
#pragma config CLKOUTEN = OFF   // Clock Out Enable bit (CLKOUT function is disabled; I/O function on RA4)
#pragma config VDDAR = HI       // VDD Range Analog Calibration Selection bit (Internal analog systems are calibrated for operation between VDD = 2.3V - 5.5V)

// CONFIG2
#pragma config MCLRE = EXTMCLR  // Master Clear Enable bit (If LVP = 0, MCLR pin is MCLR; If LVP = 1, RA3 pin function is MCLR)
#pragma config PWRTS = PWRT_OFF // Power-up Timer Selection bits (PWRT is disabled)
#pragma config WDTE = SWDTEN    // WDT enabled in software by SEN
#pragma config BOREN = OFF      // Brown-out Reset Enable bits (Brown-out Reset disabled)
#pragma config BORV = LO        // Brown-out Reset Voltage Selection bit (Brown-out Reset Voltage (VBOR) set to 1.9V)
#pragma config PPS1WAY = ON     // PPSLOCKED One-Way Set Enable bit (The PPSLOCKED bit can be set once after an unlocking sequence is executed; once PPSLOCKED is set, all future changes to PPS registers are prevented)
#pragma config STVREN = ON      // Stack Overflow/Underflow Reset Enable bit (Stack Overflow or Underflow will cause a reset)

// CONFIG3

// CONFIG4
#pragma config BBSIZE = BB512   // Boot Block Size Selection bits (512 words boot block size)
#pragma config BBEN = OFF       // Boot Block Enable bit (Boot Block is disabled)
#pragma config SAFEN = OFF      // SAF Enable bit (SAF is disabled)
#pragma config WRTAPP = OFF     // Application Block Write Protection bit (Application Block is not write-protected)
#pragma config WRTB = OFF       // Boot Block Write Protection bit (Boot Block is not write-protected)
#pragma config WRTC = OFF       // Configuration Registers Write Protection bit (Configuration Registers are not write-protected)
#pragma config WRTSAF = OFF     // Storage Area Flash (SAF) Write Protection bit (SAF is not write-protected)
#pragma config LVP = ON         // Low Voltage Programming Enable bit (Low Voltage programming enabled. MCLR/Vpp pin function is MCLR. MCLRE Configuration bit is ignored.)

// CONFIG5
#pragma config CP = OFF         // User Program Flash Memory Code Protection bit (User Program Flash Memory code protection is disabled)

#include <xc.h>
#include <stdio.h>
#include <stdlib.h>

#include "radio.h"

#define SENSOR_ADDRESS        0x44
#define BATTERY_CHECK_CYCLES  10
#define BATTERY_WARN_VOLTS    3.4f    // LiPo: warn below 3.4V (cutoff is 3.0V)

// Combined calibration constant absorbing FVR voltage and divider ratio (R1=100k, R2=82k).
// Nominal = 2.048V * (100+82)/82 = 4.546. To calibrate: apply a known voltage V to RA4,
// read the raw ADC value N, then set VBATT_CAL = V * 1023.0 / N.
#define VBATT_CAL             4.57f

// WDT timeout constants for wdtSleep(). WDTPS occupies WDTCON bits [5:1],
// SEN is bit 0. Timeouts are approximate — LFINTOSC has ±60% tolerance over
// temperature, so these are not suitable for precise timing.
#define WDT_64MS    0b00001101  // WDTPS=00110
#define WDT_128MS   0b00001111  // WDTPS=00111
#define WDT_256MS   0b00010001  // WDTPS=01000
#define WDT_512MS   0b00010011  // WDTPS=01001
#define WDT_1S      0b00010101  // WDTPS=01010
#define WDT_2S      0b00010111  // WDTPS=01011
#define WDT_4S      0b00011001  // WDTPS=01100
#define WDT_8S      0b00011011  // WDTPS=01101
#define WDT_16S     0b00011101  // WDTPS=01110

// Sleep for approximately the specified WDT period. CPU draws ~0.5uA during
// sleep vs ~120uA active at 1MHz. Use WDT_xxx constants for the timeout.
void wdtSleep(uint8_t timeout) {
    WDTCON = timeout;
    SLEEP();
    WDTCON = 0b00000000;        // Disable WDT on wake
}

#define I2C_WRITE 1
#define I2C_READ 0

void i2cWait() {
    while ((PIR1 & 0b00000010) == 0);
    PIR1 = 0;
}

void i2cStart() {
    SSP1CON2 = 0b00000001;
    i2cWait();
}

void i2cStop() {
    SSP1CON2 = 0b00000100;
    i2cWait();
}

void i2cSendAddress(uint8_t address, int write) {
    SSP1BUF = write ? address << 1 : (address << 1) | 0x01;
    i2cWait();
}

void i2cSendByte(uint8_t data) {
    SSP1BUF = data;
    i2cWait();
}

uint8_t i2cReceiveByte() {
    SSP1CON2 = 0b00001000;
    i2cWait();
    return SSP1BUF;
}

void i2cSendACK() {
    SSP1CON2 = 0b00010000;
    i2cWait();
}

void i2cSendNAK() {
    SSP1CON2 = 0b00110000;
    i2cWait();
}

void getReadings(float *ptemp, float *phumidity) {
    uint16_t raw;

    i2cStart();
    i2cSendAddress(SENSOR_ADDRESS, I2C_WRITE);
    i2cSendByte(0x2C);
    i2cSendByte(0x06);
    i2cStop();
    i2cStart();
    i2cSendAddress(SENSOR_ADDRESS, I2C_READ);

    // 2 bytes of temperature.
    raw = 256 * i2cReceiveByte();
    i2cSendACK();
    raw += i2cReceiveByte();
    i2cSendACK();

    *ptemp = ((((float) raw) / 65535) * 175) - 45;

    // 1 byte of CRC, ignore it.
    i2cReceiveByte();
    i2cSendACK();

    // 2 bytes of humidity.
    raw = 256 * i2cReceiveByte();
    i2cSendACK();
    raw += i2cReceiveByte();
    i2cSendNAK();

    i2cStop();

    *phumidity = (((float) raw) * 100 / 65535);
}

// Set the Fixed Voltage Reference (FVR) to 2.048V for use as ADC positive
// reference. ADFVR[1:0]=0b10 selects 2x gain (2.048V); FVREN enables the
// module. Polls FVRRDY (bit 6) before returning; typical start-up is 60us.
void setFVR2V() {
    FVRCON = 0b10000010;            // FVREN=1, ADFVR=0b10 (2.048V)
    while (!(FVRCON & 0b01000000)); // Wait for FVRRDY
}

// Read RA5/ANA5. Pin, ADC, and FVR are configured once at startup; this just
// powers on the ADC, acquires, converts, and powers it back off.
// Returns a 10-bit right-justified result (0-1023).
uint16_t readADC_RA5() {
    ADCON0bits.ADON = 1;            // Power on ADC
    _delay(13);                     // Acquisition time: ~52us at 1MHz (was 400 at 32MHz)
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO);          // Wait for conversion complete
    ADCON0bits.ADON = 0;            // Power off ADC
    return ((uint16_t)(ADRESH & 0x03) << 8) | ADRESL;
}

// Returns battery voltage in volts. Requires RA4 high (sensor powered).
// Calibrate VBATT_CAL by applying a known voltage and adjusting until correct.
float getBatteryVoltage() {
    uint16_t raw = readADC_RA5();
    return (raw / 1023.0f) * VBATT_CAL;
}

/*
 * SHT31 Sensor:
 *   RA4 = power
 *   RC4 = CLOCK (yellow)
 *   RC5 = DATA (green)
 * LED:
 *   RC3
 */

int main(int argc, char** argv) {
    float temperature, humidity;
    float vBatt;
    char s[32];
    static uint8_t cycleCount = 0;

    // Timer 1 using 1MHz.
    T1CLK = 0b00000101;

    ANSELA = 0x00;
    TRISA = 0x00;
    PORTA = 0x00;

    // Initialise I2C at 100KHz; set MISO input.
    ANSELC = 0x00;
    TRISC = 0b00110001;
    //PORTC = 0x00;
    SSP1CLKPPS = 0b00010100;
    SSP1DATPPS = 0b00010101;
    RC4PPS = 0x07;
    RC5PPS = 0x08;
    SSP1ADD = 0x01;                 // 125KHz I2C at 1MHz FOSC (was 0x4F for 32MHz)

    // Configure RA5 as analog input and set up ADC. These registers all persist
    // through sleep/wake so they only need to be written once.
    TRISAbits.TRISA5 = 1;           // RA5 as input
    ANSELAbits.ANSA5 = 1;           // RA5 as analog
    ADCON1 = 0b11110011;            // FM=1 (right-justified), CS=111 (ADCRC ~2us TAD), PREF=11 (FVR)
    ADCON0 = 0b00010100;            // CHS=000101 (RA5/ANA5), ON=0

    // Enable FVR at 2.048V. FVRCON persists through sleep/wake.
    setFVR2V();

    reset();
    initialise();

    while (1) {
        vBatt = 0.0f;

        // Power up sensor and give it time to settle.
        LATA |= 0b00010000;
        wdtSleep(WDT_1S);           // Sensor settle (~1s); exact duration not critical

        // Enable I2C.
        SSP1CON1 = 0b00101000;

        getReadings(&temperature, &humidity);

        // Disable I2C.
        SSP1CON1 = 0b00000000;

        // Read battery voltage every BATTERY_CHECK_CYCLES while RA4 is still
        // high (the divider on RA5 is only live when RA4 powers the sensor).
        if (++cycleCount >= BATTERY_CHECK_CYCLES) {
            cycleCount = 0;
            vBatt = getBatteryVoltage();
        }

        // Power down sensor.
        LATA &= ~0b00010000;

        //reset();
        //initialise();
        initialiseAfterPowerDown();

        sprintf(s, "%.1f", temperature);
        transmitSet(BRIDGE_ADDRESS, "sensors/temp-1", s);
        wdtSleep(WDT_256MS);        // Allow CC1101 to finish transmitting (~106ms at 2.4kbaud)

        sprintf(s, "%.1f", humidity);
        transmitSet(BRIDGE_ADDRESS, "sensors/humidity-1", s);
        wdtSleep(WDT_256MS);        // Allow CC1101 to finish transmitting (~106ms at 2.4kbaud)

        if (vBatt > 0.0f) {
            sprintf(s, "%.2f", vBatt);
            transmitSet(BRIDGE_ADDRESS, "sensors/battery-1", s);
            wdtSleep(WDT_256MS);        // Allow CC1101 to finish transmitting (~106ms at 2.4kbaud)

//            if (vBatt < BATTERY_WARN_VOLTS) {
//                transmitSet(BRIDGE_ADDRESS, "sensors/battery-1/alert", "low");
//                wdtSleep(WDT_256MS);        // Allow CC1101 to finish transmitting (~106ms at 2.4kbaud)
//            }
        }

        powerDown();

        wdtSleep(WDT_8S);
    }
}