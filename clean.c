/**
 * 4WD Robot with Obstacle Avoidance
 * 
 * Hardware:
 * - PIC18F45K22 Microcontroller
 * - L298N Motor Driver
 * - Ultrasonic Sensor (HC-SR04)
 * - SG90 Servo Motor
 * - 4 DC Motors
 */

#include <p18f45k22.h>
#include <delays.h>

//==============================================================================
// Pin Definitions and Constants
//==============================================================================

// Motor control pins
#define MOTOR_LEFT_FWD     LATDbits.LATD0
#define MOTOR_LEFT_REV     LATDbits.LATD1
#define MOTOR_RIGHT_FWD    LATDbits.LATD2
#define MOTOR_RIGHT_REV    LATDbits.LATD3

// Ultrasonic sensor pins
#define TRIGGER            LATCbits.LATC0
#define ECHO               PORTCbits.RC3

// Servo motor pin
#define SERVO_PIN          LATBbits.LATB5
#define SERVO_TRIS         TRISBbits.TRISB5

// Distance thresholds (cm)
#define STOP_DISTANCE      20
#define SLOW_DISTANCE      40
#define SAFE_DISTANCE      70

// Speed settings (PWM duty cycle)
#define MAX_SPEED          100
#define SLOW_SPEED         40
#define MIN_SPEED          60

// Configuration settings
#pragma config FOSC = INTIO67  // Internal oscillator

//==============================================================================
// Function Prototypes
//==============================================================================

// Initialization functions
void setup(void);
void configureIO(void);
void configurePWM(void);

// Motor control functions
void setPWMDuty(unsigned char left, unsigned char right);
void moveForward(unsigned char speed);
void moveBackward(unsigned char speed);
void turnLeft(unsigned char speed);
void turnRight(unsigned char speed);
void stopMotors(void);

// Sensor functions
unsigned int measureDistance(void);
void setServoDegree(unsigned char angle);

// Utility functions
void delay_us(unsigned int us);
void delay_ms(unsigned int ms);
void delay_mss(unsigned int ms);

//==============================================================================
// Global Variables
//==============================================================================

unsigned int pulse_us = 0;
unsigned int distance = 0;
unsigned int j = 0;

//==============================================================================
// Main Program
//==============================================================================

void main(void) {
    // Initialize system
    setup();
    stopMotors();
    delay_ms(500);

    while (1) {
        // Center servo and measure distance
        setServoDegree(90);
        distance = measureDistance();

        // Handle invalid measurements
        if (distance < 4) {
            distance = 255;  // Treat as no obstacle
        } 
        // Obstacle detected - take evasive action
        else if (distance < 65 && distance > 5) {
            // Stop and back up
            stopMotors();
            delay_ms(400);
            moveBackward(MAX_SPEED);
            delay_ms(300);
            stopMotors();
            delay_ms(200);

            // Check right side for clearance
            for (j = 0; j < 20; j++) {
                setServoDegree(0);
                delay_mss(20);  // Send ~20 pulses over ~400ms
            }

            distance = measureDistance();
            if (distance > SAFE_DISTANCE) {
                // Turn right if clear
                setServoDegree(90);
                turnRight(MAX_SPEED);
                delay_ms(200);
                moveForward(MAX_SPEED);
                delay_ms(100);
            } else {
                // Check left side for clearance
                setServoDegree(180);
                delay_mss(200);
                setServoDegree(180);
                delay_mss(200);
                distance = measureDistance();
                
                if (distance > SAFE_DISTANCE) {
                    // Turn left if clear
                    setServoDegree(90);
                    turnLeft(MAX_SPEED);
                    delay_ms(200);
                    moveForward(MAX_SPEED);
                    delay_ms(100);
                } else {
                    // Turn right for longer if both sides blocked
                    turnRight(MAX_SPEED);
                    delay_ms(550);
                    stopMotors();
                    delay_ms(300);
                }
            }
        } 
        // Medium distance - move slowly
        else if (distance >= 65 && distance < 250) {
            moveForward(SLOW_SPEED);
        } 
        // Clear path - move at full speed
        else {
            moveForward(MAX_SPEED);
        }
    }
}

//==============================================================================
// Initialization Functions
//==============================================================================

/**
 * Initialize all system components
 */
void setup(void) {
    // Configure 16 MHz internal oscillator
    OSCCON = 0b01110000;
    OSCTUNEbits.PLLEN = 0;
    while (!OSCCONbits.HFIOFS);  // Wait for oscillator stability

    // Configure I/O ports and peripherals
    configureIO();
    configurePWM();

    // Configure Timer1 for ultrasonic sensor
    T1CONbits.T1CKPS = 0b00;     // 1:1 prescaler
    T1CONbits.TMR1CS = 0b00;     // Internal clock (FOSC/4)
    T1CONbits.T1RD16 = 1;        // 16-bit read/write mode
    T1CONbits.TMR1ON = 0;        // Timer off initially

    // Configure servo pin
    SERVO_TRIS = 0;  // Set as output
    SERVO_PIN = 0;   // Initialize low
}

/**
 * Configure I/O ports
 */
void configureIO(void) {
    // Disable analog on PORTC
    ANSELC = 0x00;
    
    // Ultrasonic sensor pins
    TRISCbits.TRISC0 = 0;  // Trigger as output
    TRISCbits.TRISC3 = 1;  // Echo as input

    // PWM pins
    TRISCbits.TRISC1 = 0;  // CCP2 as output
    TRISCbits.TRISC2 = 0;  // CCP1 as output
    ANSELCbits.ANSC2 = 0;  // Disable analog on CCP1

    // Motor control pins (RD0-RD3)
    TRISD &= 0xF0;  // Set RD0-RD3 as outputs
    LATD &= 0xF0;   // Initialize low

    // PORTB configuration (for servo)
    TRISB = 0x00;   // All outputs
    LATB = 0x00;    // Initialize low
    ANSELB = 0x00;  // Disable analog
}

/**
 * Configure PWM for motor speed control
 */
void configurePWM(void) {
    // Timer2 configuration for ~1 kHz PWM at Fosc = 16 MHz
    PR2 = 199;               // PWM period
    T2CON = 0b00000101;      // Timer2 ON, prescaler 4

    // CCP module timer selection
    CCPTMRS0bits.C1TSEL = 0b00;  // CCP1 uses Timer2
    CCPTMRS0bits.C2TSEL = 0b00;  // CCP2 uses Timer2

    // Configure CCP modules for PWM mode
    CCP1CON = 0b00001100;    // PWM mode
    CCP2CON = 0b00001100;    // PWM mode

    // Initialize duty cycles to 0
    CCPR1L = 0;              // Left motors
    CCP1CONbits.DC1B = 0;
    
    CCPR2L = 0;              // Right motors
    CCP2CONbits.DC2B = 0;
}

//==============================================================================
// Motor Control Functions
//==============================================================================

/**
 * Set PWM duty cycle for left and right motors
 * 
 * @param left  Left motor duty cycle (0-100)
 * @param right Right motor duty cycle (0-100)
 */
void setPWMDuty(unsigned char left, unsigned char right) {
    unsigned int dutyL = 0;
    unsigned int dutyR = 0;
    
    // Different scaling factor for slow speed (40)
    if (left == 40 && right == 40) {
        dutyL = ((unsigned int)left * (PR2 + 1) * 4) / 9;
        dutyR = ((unsigned int)right * (PR2 + 1) * 4) / 9;
    } else {
        dutyL = ((unsigned int)left * (PR2 + 1) * 4) / 5;
        dutyR = ((unsigned int)right * (PR2 + 1) * 4) / 5;
    }
    
    // Set CCP1 (left motor) duty cycle
    CCPR1L = dutyL >> 2;
    CCP1CONbits.DC1B = dutyL & 0x03;
    
    // Set CCP2 (right motor) duty cycle
    CCPR2L = dutyR >> 2;
    CCP2CONbits.DC2B = dutyR & 0x03;
}

/**
 * Move robot forward
 * 
 * @param speed Motor speed (0-100)
 */
void moveForward(unsigned char speed) {
    MOTOR_LEFT_FWD = 1;
    MOTOR_LEFT_REV = 0;
    MOTOR_RIGHT_FWD = 1;
    MOTOR_RIGHT_REV = 0;
    setPWMDuty(speed, speed);
}

/**
 * Move robot backward
 * 
 * @param speed Motor speed (0-100)
 */
void moveBackward(unsigned char speed) {
    MOTOR_LEFT_FWD = 0;
    MOTOR_LEFT_REV = 1;
    MOTOR_RIGHT_FWD = 0;
    MOTOR_RIGHT_REV = 1;
    setPWMDuty(speed, speed);
}

/**
 * Turn robot left
 * 
 * @param speed Motor speed (0-100)
 */
void turnLeft(unsigned char speed) {
    MOTOR_LEFT_FWD = 0;
    MOTOR_LEFT_REV = 1;
    MOTOR_RIGHT_FWD = 1;
    MOTOR_RIGHT_REV = 0;
    setPWMDuty(speed, speed);
}

/**
 * Turn robot right
 * 
 * @param speed Motor speed (0-100)
 */
void turnRight(unsigned char speed) {
    MOTOR_LEFT_FWD = 1;
    MOTOR_LEFT_REV = 0;
    MOTOR_RIGHT_FWD = 0;
    MOTOR_RIGHT_REV = 1;
    setPWMDuty(speed, speed);
}

/**
 * Stop all motors
 */
void stopMotors(void) {
    MOTOR_LEFT_FWD = 0;
    MOTOR_LEFT_REV = 0;
    MOTOR_RIGHT_FWD = 0;
    MOTOR_RIGHT_REV = 0;
    setPWMDuty(0, 0);
}

//==============================================================================
// Sensor Functions
//==============================================================================

/**
 * Measure distance using ultrasonic sensor
 * 
 * @return Distance in centimeters
 */
unsigned int measureDistance(void) {
    unsigned int pulse_ticks = 0;
    unsigned int ddistance = 0;  // Using ddistance as in original code

    // Reset Timer1
    TMR1H = 0;
    TMR1L = 0;
    PIR1bits.TMR1IF = 0;
    
    // Generate 10µs trigger pulse
    TRIGGER = 0;
    Nop();
    Nop();
    TRIGGER = 1;
    Delay10TCYx(10);
    TRIGGER = 0;

    // Wait for echo pulse
    while (!ECHO) {}
    T1CONbits.TMR1ON = 1;  // Start timer
    while (ECHO) {}        // Wait for echo to end
    T1CONbits.TMR1ON = 0;  // Stop timer

    // Calculate pulse duration
    pulse_ticks = (unsigned int)TMR1L;
    pulse_ticks |= ((unsigned int)TMR1H << 8);

    // Convert to distance (cm)
    ddistance = pulse_ticks / 58;
    return ddistance;  // Return local variable
}

/**
 * Set servo angle
 * 
 * @param angle Angle in degrees (0, 90, or 180)
 */
void setServoDegree(unsigned char angle) {
    unsigned int pulse_us = 0;

    // Convert angle to pulse width
    if (angle == 0) {
        pulse_us = 90;         // Right position
    } else if (angle == 90) {
        pulse_us = 270;        // Center position
    } else if (angle == 180) {
        pulse_us = 365;        // Left position
    }

    // Generate servo pulse
    SERVO_PIN = 1;
    delay_us(pulse_us);
    SERVO_PIN = 0;
    delay_us(3625 - pulse_us);  // Complete 20ms cycle
}

//==============================================================================
// Utility Functions
//==============================================================================

/**
 * Microsecond delay using NOPs
 * 
 * @param us Microseconds to delay
 */
void delay_us(unsigned int us) {
    unsigned int i;
    for (i = 0; i < us; i++) {
        Nop();  // 1 µs per Nop at 16 MHz
    }
}

/**
 * Millisecond delay using delay library
 * 
 * @param ms Milliseconds to delay
 */
void delay_ms(unsigned int ms) {
    unsigned int i;
    for (i = 0; i < ms; i++) {
        Delay1KTCYx(4);  // 1ms at 16MHz
    }
}

/**
 * Alternative millisecond delay using NOPs
 * 
 * @param ms Milliseconds to delay
 */
void delay_mss(unsigned int ms) {
    unsigned int i, j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 1000; j++) {
            Nop();  // 1 µs × 1000 = 1 ms
        }
    }
}