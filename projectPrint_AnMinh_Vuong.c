// AnMinh Vuong 3/26/25
//
//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL Evaluation Board
// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz


// Motors:
// PD1 - IN2
// PD0 - IN1
// PC4 - PWM - EN1
// PD3 - IN4
// PD2 - IN3
// PC5 - PWM - EN2

// Gyro Connections
// PA6 - SCL
// PA7 - SDA

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "clock.h"
#include "wait.h"
#include "uart0.h"
#include "gpio.h"
#include "tm4c123gh6pm.h"

// TM4C Macros
#define I2C1SCL PORTA,6
#define I2C1SDA PORTA,7
#define MOTOR_1_MASK        16
#define MOTOR_2_MASK        32
#define PUSH_BUTTON_MASK    16
#define IN1_MASK             1
#define IN2_MASK             2
#define IN3_MASK             4
#define IN4_MASK             8
#define EN1_MASK            16
#define EN2_MASK            32
#define PUSH_BUTTON (*((volatile uint32_t *)(0x42000000 + (0x400253FC - 0x40000000) * 32 + 4 * 4)))
#define IN1 (*((volatile uint32_t *)(0x42000000 + (0x400073FC - 0x40000000)*32 + 0*4)))  // PD0
#define IN2 (*((volatile uint32_t *)(0x42000000 + (0x400073FC - 0x40000000)*32 + 1*4)))  // PD1
#define IN3 (*((volatile uint32_t *)(0x42000000 + (0x400073FC - 0x40000000)*32 + 2*4)))  // PD2
#define IN4 (*((volatile uint32_t *)(0x42000000 + (0x400073FC - 0x40000000)*32 + 3*4)))  // PD3
#define EN1 (*((volatile uint32_t *)(0x42000000 + (0x400063FC - 0x40000000)*32 + 4*4)))  // PC4
#define EN2 (*((volatile uint32_t *)(0x42000000 + (0x400063FC - 0x40000000)*32 + 5*4)))  // PC5

// ICM20948 Macros
#define ICM20948_ADDR        0x69         // default when AD0=0 :contentReference[oaicite:0]{index=0}
#define ICM20948_BANK_SEL    0x7F         // Bank Select register :contentReference[oaicite:1]{index=1}
#define ICM20948_BANK0       0x00         // Select Bank 0
#define ICM20948_BANK1       0x10         // Select Bank 1
#define ICM20948_BANK2       0x20         // Select Bank 2
#define ICM20948_BANK3       0x30         // Select Bank 3
#define ICM20948_WHO_AM_I    0x00
#define ICM20948_WHO_AM_I_VAL 0xEA
#define ICM20948_GYRO_YOUT_H   0x35
#define ICM20948_GYRO_YOUT_L   0x36
#define ICM20948_ACCEL_YOUT_H  0x2F
#define ICM20948_ACCEL_YOUT_L  0x30

#define ACCEL_SENS  16384.0f

// UART Macros
#define MAX_CHARS 80
#define MAX_FIELDS 5

// PID Macros
#define KP 18.0f
#define KI 5.0f
#define KD 4.0f
#define MAX_CTL 100.0f
#define ALPHA 0.8f    // IIR for dynamics
#define BETA 0.001f  // IIR for very slow bias drift
#define OUTLIER 100.0f  // dps threshold to declare an outlier
#define RAW_TH 250      // raw gyro threshold
#define RAW_TH_F (RAW_TH * inv)  // equivalent in dps
#define DUTY_DEAD_ZONE  800
#define MIN_DRIVE   7500


static float bias = 0.0f;
static float errInt = 0.0f;

static float dps_filt = 0.0f;
const float KP_angle = 15.0f;   // try 10–30
const float KD_vel = 1.0f;   // try 0.5–2
const float DEAD_ANG = 0.5f;   // dead-zone on angle
const float DEAD_DPS = 0.5f;   // dead-zone on rate
const float dt = 0.005f;    // 5 ms loop
const float I_MAX = 1000.0f;

typedef struct _USER_DATA
{
    char buffer[MAX_CHARS+1];
    uint8_t fieldCount;
    uint8_t fieldPosition[MAX_FIELDS];
    char fieldType[MAX_FIELDS];
} USER_DATA;


//-----------------------------------------------------------------------------
// Subroutines (Hardware)
//-----------------------------------------------------------------------------

bool motorFwd = true;
static float angleY = 0.0f;
float lastDps = 0;
const float inv = 1.0f/131.0f;  // raw -> dps

// Initialize Hardware
void initHw()
{
    // Initialize system clock to 40 MHz
    initSystemClockTo40Mhz();

    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R0;    // enable Port A GPIO clock
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R1;    // enable Port B GPIO clock
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R2;    // enable Port C GPIO clock
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R3;    // enable Port D GPIO clock
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R4;    // enable Port E GPIO clock
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R5;    // enable Port F GPIO clock
    SYSCTL_RCGCPWM_R |= SYSCTL_RCGCPWM_R0;      // enable PWM 0
    SYSCTL_RCGCI2C_R |= SYSCTL_RCGCI2C_R0;      // enable I2C
    SYSCTL_RCGCI2C_R |= SYSCTL_RCGCI2C_R1;
    _delay_cycles(3);
    _delay_cycles(3);

    I2C1_MCR_R = I2C_MCR_MFE;                  // Master Function Enable
    I2C1_MTPR_R = 19;  // 100 kHz @ 40 MHz system clock

    GPIO_PORTA_AFSEL_R |= (1 << 6) | (1 << 7);   // PA6, PA7 I2C
    //GPIO_PORTA_ODR_R |= (1 << 6) | (1 << 7);   // SCL & SDA needs open-drain
    GPIO_PORTA_ODR_R |= (1 << 7);                // SDA needs open-drain
    GPIO_PORTA_PUR_R |= (1 << 6) | (1 << 7);
    GPIO_PORTA_DEN_R |= (1 << 6) | (1 << 7);     // Digital enable
    GPIO_PORTA_PCTL_R &= ~(GPIO_PCTL_PA6_M | GPIO_PCTL_PA7_M);
    GPIO_PORTA_PCTL_R |= GPIO_PCTL_PA6_I2C1SCL | GPIO_PCTL_PA7_I2C1SDA;

    GPIO_PORTD_DIR_R |= IN1_MASK | IN2_MASK | IN3_MASK | IN4_MASK;
    GPIO_PORTD_DEN_R |= IN1_MASK | IN2_MASK | IN3_MASK | IN4_MASK;

    GPIO_PORTC_DIR_R |= EN1_MASK | EN2_MASK;
    GPIO_PORTC_DEN_R   |= EN1_MASK | EN2_MASK;   // PC4 & PC5 digital enable
    GPIO_PORTC_AFSEL_R |= EN1_MASK | EN2_MASK;   // PC4 & PC5 alternate (PWM)

    GPIO_PORTC_DEN_R |= MOTOR_1_MASK | MOTOR_2_MASK;
    GPIO_PORTC_AFSEL_R |= MOTOR_1_MASK | MOTOR_2_MASK;
    GPIO_PORTC_PCTL_R &= ~(GPIO_PCTL_PC4_M | GPIO_PCTL_PC5_M);
    GPIO_PORTC_PCTL_R |= GPIO_PCTL_PC4_M0PWM6 | GPIO_PCTL_PC5_M0PWM7;

    SYSCTL_SRPWM_R = SYSCTL_SRPWM_R0;
    SYSCTL_SRPWM_R = 0;
    PWM0_3_CTL_R = 0;

    PWM0_3_GENA_R |= PWM_3_GENA_ACTCMPAD_ONE | PWM_3_GENA_ACTLOAD_ZERO;
    PWM0_3_GENB_R |= PWM_3_GENB_ACTCMPBD_ONE | PWM_3_GENB_ACTLOAD_ZERO;

    PWM0_3_LOAD_R = 10000; // 40 Mhz / 1024

    PWM0_3_CMPA_R = 0;
    PWM0_3_CMPB_R = 0;
    PWM0_3_CTL_R = PWM_0_CTL_ENABLE;
    PWM0_ENABLE_R |= PWM_ENABLE_PWM6EN | PWM_ENABLE_PWM7EN;

    GPIO_PORTF_DIR_R &= ~PUSH_BUTTON_MASK;
    GPIO_PORTF_DEN_R |= PUSH_BUTTON_MASK;
    GPIO_PORTF_PUR_R |= PUSH_BUTTON_MASK;

}

void waitPbPress(void)
{
    while(PUSH_BUTTON);
}

void writeI2C1(uint8_t addr, uint8_t reg, uint8_t data)
{
    // Send Address + Register Address
    I2C1_MSA_R = addr << 1;  // 7-bit address + Write (W=0)
    I2C1_MDR_R = reg;       // Register Address
    I2C1_MCS_R = I2C_MCS_START | I2C_MCS_RUN;  // Start + Run

    while (I2C1_MCS_R & I2C_MCS_BUSY); // Wait for transaction to complete
    if (I2C1_MCS_R & I2C_MCS_ERROR)   // Error handling
    {
        I2C1_MCS_R = I2C_MCS_STOP;  // Send STOP to reset the bus
        return; // Exit function if error occurs
    }

    // Send Data
    I2C1_MDR_R = data;      // Data to write
    I2C1_MCS_R = I2C_MCS_RUN | I2C_MCS_STOP;  // Run + Stop

    while (I2C1_MCS_R & I2C_MCS_BUSY); // Wait for transaction to complete
    if (I2C1_MCS_R & I2C_MCS_ERROR)   // Error handling
    {
        I2C1_MCS_R = I2C_MCS_STOP;  // Send STOP to reset the bus
        return; // Exit function if error occurs
    }

}

initICM20948()
{
    writeI2C1(ICM20948_ADDR, 0x7F, ICM20948_BANK0);   // Select Bank 0

    waitMicrosecond(1500);

    writeI2C1(ICM20948_ADDR, 0x06, 0x01);

    // Turn off Sleep (0x41 -> 0x01)

    waitMicrosecond(100);

    writeI2C1(ICM20948_ADDR, 0x7F, ICM20948_BANK2);   // Bank 2

    waitMicrosecond(100);

    writeI2C1(ICM20948_ADDR, 0x01, 0x01);   // Digital Low Pass Filter (DLPF) enable

    waitMicrosecond(100);

    writeI2C1(ICM20948_ADDR, 0x7F, ICM20948_BANK0);   // Bank 0

    waitMicrosecond(100);

    writeI2C1(ICM20948_ADDR, 0x07, 0x00);   // Gyroscope on

    waitMicrosecond(100);

    // 0b00000001
    // [7:6] - nothing
    // [5:3] - Gyro Low pass filter config, currently on
    // [2:1] - Gyro FS Select, currently at 00 -> +- 250 dps = 131
    // [0]   - Gyro F choice, currently at 1, enable gyro DLPF
}

void initI2c1(void)
{
    // Enable clocks
    SYSCTL_RCGCI2C_R |= SYSCTL_RCGCI2C_R1;  // Enable I2C1 clock
    _delay_cycles(3);
    enablePort(PORTA);

    // Configure I2C
    selectPinPushPullOutput(I2C1SCL);  // Set SCL as push-pull
    setPinAuxFunction(I2C1SCL, GPIO_PCTL_PA6_I2C1SCL); // Configure PA6 for I2C1 SCL
    selectPinOpenDrainOutput(I2C1SDA);  // Set SDA as open-drain
    setPinAuxFunction(I2C1SDA, GPIO_PCTL_PA7_I2C1SDA); // Configure PA7 for I2C1 SDA

    GPIO_PORTA_PUR_R |= (1 << 6) | (1 << 7);

    // Configure I2C1 peripheral
    I2C1_MCR_R = 0;           // Disable before configuration
    I2C1_MTPR_R = 19;         // (40MHz/2) / (6+4) / (19+1) = 100kbps
    I2C1_MCR_R = I2C_MCR_MFE; // Enable master mode
    I2C1_MCS_R = I2C_MCS_STOP; // Ensure STOP condition
}

//putsUart0("I2C1: Write failed\r\n");
//putsUart0("I2C1: Read failed\r\n");

uint8_t readI2C1(uint8_t addr, uint8_t reg)
{
    uint8_t data = 0xFF;

    // Open
    I2C1_MSA_R = addr << 1;
    I2C1_MDR_R = reg;
    I2C1_MCS_R = I2C_MCS_START | I2C_MCS_RUN;

    while (I2C1_MCS_R & I2C_MCS_BUSY);
    if (I2C1_MCS_R & I2C_MCS_ERROR)
    {
        putsUart0("I2C1: Write failed\r\n");
        I2C1_MCS_R = I2C_MCS_STOP;
        return data;
    }

    // Read
    I2C1_MSA_R = (addr << 1) | 0x01;
    I2C1_MCS_R = I2C_MCS_START | I2C_MCS_RUN | I2C_MCS_STOP;

    while (I2C1_MCS_R & I2C_MCS_BUSY);
    if (I2C1_MCS_R & I2C_MCS_ERROR)
    {
        putsUart0("I2C1: Read failed\r\n");
        I2C1_MCS_R = I2C_MCS_STOP;
        return data;
    }

    data = I2C1_MDR_R;
    return data;
}

void direction(void) {
    motorFwd = !motorFwd;

    if (motorFwd) {
        // Motor 1 forward
        IN1 = 1;  // PD0 high
        IN2 = 0;  // PD1 low
        // Motor 2 forward
        IN3 = 1;  // PD2 high
        IN4 = 0;  // PD3 low
    } else {
        // Motor 1 reverse
        IN1 = 0;  // PD0 low
        IN2 = 1;  // PD1 high
        // Motor 2 reverse
        IN3 = 0;  // PD2 low
        IN4 = 1;  // PD3 high
    }

}

//-----------------------------------------------------------------------------
// Subroutines (UART)
//-----------------------------------------------------------------------------

void getsUart0(USER_DATA *data)
{
    int count = 0;
    while (count < MAX_CHARS)
    {
        char c = getcUart0();

        if ((c == 8 || c == 127) && count > 0) //checks for backspace
        {
            count --;
        }
        else if (c == 13 || c == 10 || c == '\n') //checks for enter key
        {
            break;
        }
        else if (c >= 32) //checks for space and printable characters
        {
            data->buffer[count] = c;
            count ++;
        }

    }
    data->buffer[count] = 0;
    return;
}

void parseFields(USER_DATA *data)
{
    data->fieldCount = 0;

    char current;
    char prev = '\0';

    int i = 0;
    for (i = 0; i < MAX_CHARS && data->buffer[i] != '\0' && data->fieldCount < MAX_FIELDS; i ++)
    {
        bool alpha = (data->buffer[i] > 64 && data->buffer[i] < 91) || (data->buffer[i] > 96 && data->buffer[i] < 123);
        bool numeric = data->buffer[i] > 47 && data->buffer[i] < 58;

        current = data->buffer[i];

        if(prev == '\0' && current != '\0')
                {
                    if(alpha)
                    {
                        data->fieldPosition[data->fieldCount] = i;
                        data->fieldType[data->fieldCount] = 'a';
                        data->fieldCount++;
                    }
                    else if(numeric)
                    {
                        data->fieldPosition[data->fieldCount] = i;
                        data->fieldType[data->fieldCount] = 'n';
                        data->fieldCount++;
                    }
                }
                if(!(alpha || numeric))
                {
                    data->buffer[i] = '\0';
                    current = '\0';
                }
                prev = current;
    }
    return;
}

char* getFieldString(USER_DATA* data, uint8_t fieldNumber)
{
    if (fieldNumber <= data->fieldCount)
    {
        return &data->buffer[data->fieldPosition[fieldNumber]];
    }
    else
    {
        return NULL;
    }

}


bool strComp(char strA[], char strB[])
{
    int i;
    for (i = 0; strA[i] != 0; i++)
    {
        if (strA[i] != strB[i])
            return false;
    }
    return true;
}

bool isCommand(USER_DATA* data, const char strCommand[], uint8_t minArguments)
{
    char* firstField = getFieldString(data, 0);
    if(!(strComp(strCommand, firstField)))
    {
        return false;
    }

    if ((data->fieldCount - 1) < minArguments)
    {
        return false;
    }

    return true;
}

//-----------------------------------------------------------------------------
// Subroutines (PID and Control Logic)
//-----------------------------------------------------------------------------

void updateAngle(float dps, float dt)  // dt in seconds
{
    angleY += dps * dt; // basic integration
}

float convertRawToDps(int16_t raw)
{
    return raw / 131.0f;  // because 131 LSB/dps at ±250 dps
}

static int16_t readGyroYraw(void) {
    // select Bank 0
    writeI2C1(ICM20948_ADDR, ICM20948_BANK_SEL, ICM20948_BANK0);
    waitMicrosecond(10);

    // read the two bytes
    uint8_t hi = readI2C1(ICM20948_ADDR, ICM20948_GYRO_YOUT_H);
    uint8_t lo = readI2C1(ICM20948_ADDR, ICM20948_GYRO_YOUT_L);
    return (int16_t)((hi << 8) | lo);
}

float readAccelY(void) {
    // select bank 0
    writeI2C1(ICM20948_ADDR, ICM20948_BANK_SEL, ICM20948_BANK0);
    waitMicrosecond(10);

    uint8_t yh = readI2C1(ICM20948_ADDR, ICM20948_ACCEL_YOUT_H);
    uint8_t yl = readI2C1(ICM20948_ADDR, ICM20948_ACCEL_YOUT_L);
    int16_t rawY = (int16_t)((yh << 8) | yl);
    return (float)rawY / ACCEL_SENS;
}

static void printGyroY(void) {
    int16_t raw = readGyroYraw();
    float dps = convertRawToDps(raw);
    char buf[64];
    // print signed raw value
    snprintf(buf, sizeof(buf), "Gyro Y raw: %6d | %6.2f dps\r\n", raw, dps);
    putsUart0(buf);
}

void verifyConnection()
{
    putsUart0("Selecting bank 0 for WHO_AM_I...\r\n");
    writeI2C1(ICM20948_ADDR, ICM20948_BANK_SEL, ICM20948_BANK0); // Bank 0
    waitMicrosecond(100);

    putsUart0("Attempting WHO_AM_I read...\r\n");
    uint8_t test = readI2C1(ICM20948_ADDR, ICM20948_WHO_AM_I);

    char buf[64] = {0};
    snprintf(buf, sizeof(buf), "Expecting 0xEA\n Reading: 0x%02X\n", test);
    putsUart0(buf);

    if (test == 0xEA)
        putsUart0("Good to go\n");
    else
        putsUart0("No ICM-20948 detected\n");
}

//-----------------------------------------------------------------------------
// Main
//-----------------------------------------------------------------------------

int main(void)
{
    // Initialize hardware
    initHw();
    initI2c1();
    initUart0();

    setUart0BaudRate(115200, 40e6);

    putsUart0("UART up and running.\n");

    IN1 = 1;  // PD0 high
    IN2 = 0;  // PD1 low
    // Motor 2 forward
    IN3 = 1;  // PD2 high
    IN4 = 0;  // PD3 low

    waitMicrosecond(1000000); // wait 1 second

    PWM0_3_CMPA_R = 9999; // 90% duty cycle warm-up
    PWM0_3_CMPB_R = 9999;

    waitMicrosecond(3000000); // buffer 3 s

    direction();

    waitMicrosecond(3000000); // buffer 3 s

    putsUart0("About to access IMU...\n");

    // initialize the IMU
    initICM20948();
    putsUart0("IMU access complete\n");
    verifyConnection();
    putsUart0("\r\n=== Gyro Y Test ===\r\n");

    direction();

    while (true) {
        // 1) Read gyro
        int16_t raw = readGyroYraw();
        float  dps = raw * inv;
        // 1a) Very slow bias drift removal (BETA)
        bias = BETA * dps + (1.0f - BETA) * bias;
        float dps_corr = dps - bias;

        // 2) Clamp noise
        if (abs(raw) < RAW_TH) {
            dps_filt = 0.0f;
        } else {
            dps_filt = ALPHA * dps_filt + (1.0f - ALPHA) * dps_corr;
            angleY  += dps_filt * dt;
        }

        // 2a) **Accelerometer-based drift correction** (very slow)
        // Read accel Y, compute tilt angle, then blend:
        float ay = readAccelY();                            // in G
        float accelAng = asinf(ay) * (180.0f / M_PI);       // degrees
        angleY = ALPHA * (angleY + dps_filt * dt) + (1.0f - ALPHA) * accelAng;  // tiny nudge

        // 3) PID
        errInt += angleY * dt;
        if (errInt > I_MAX)  errInt = I_MAX;
        if (errInt < -I_MAX) errInt = -I_MAX;

        float u = KP * angleY + KI * errInt + KD * dps_filt;

        // 4) Deadband
        if (fabsf(angleY) < DEAD_ANG && fabsf(dps_filt) < DEAD_DPS) {
            IN1 = IN2 = IN3 = IN4 = 0;
            PWM0_3_CMPA_R = PWM0_3_CMPB_R = 0;
            errInt = 0.0f;
        } else {
            bool forward = (angleY > 0.0f);

            if (forward) {
                IN1 = IN3 = 0;
                IN2 = IN4 = 1;
            } else {
                IN1 = IN3 = 1;
                IN2 = IN4 = 0;
                u = -u;  // Make u positive
            }

            // 5) Clamp u before converting to duty
            if (u > MAX_CTL) u = MAX_CTL;
            if (u < 0.0f)     u = 0.0f;

            uint16_t duty = (uint16_t)((u / MAX_CTL) * 9999);

            if (duty > 0 && duty < MIN_DRIVE) {
                if (duty < DUTY_DEAD_ZONE) {
                    duty = 0;  // ignore jitters
                } else {
                    duty = MIN_DRIVE;  // jump to MIN_DRIVE only if u is strong enough
                }
            }

            PWM0_3_CMPA_R = PWM0_3_CMPB_R = duty;
        }

        // diagnostics
        char buf[80];
        snprintf(buf, sizeof(buf),
            "raw:%6d  dps:%6.2f  corr:%6.2f  filt:%6.2f  u:%6.2f  duty:%4u\r\n",
            raw, dps, dps_corr, dps_filt, u,
            PWM0_3_CMPA_R);
        putsUart0(buf);

        waitMicrosecond(5000);  // 5 ms

    }

}
