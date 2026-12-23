#pragma once

#include <Arduino.h>
#include <L298N.h>
#include <QTRSensors.h>

#ifndef SERIAL_BAUD
    #define SERIAL_BAUD 9600
#endif

#ifndef BASE_SPEED
    #define BASE_SPEED 230
#endif

#ifndef IR_MAX_THRESHOLD
    #define IR_MAX_THRESHOLD 980
#endif

#if !defined(MOTOR_RIGHT_EN) || !defined(MOTOR_LEFT_EN) || !defined(MOTOR_RIGHT_IN1) || !defined(MOTOR_RIGHT_IN2) || !defined(MOTOR_LEFT_IN1) || !defined(MOTOR_LEFT_IN2)
    #error All motor pins aren't defined
#endif

#if !defined(SONAR_TRIG) || !defined(SONAR_ECHO)
    #error Sonar pins aren't defined 
#endif

#if !defined(MOTOR_LEFT_EN) || !defined(MOTOR_LEFT_IN1) || !defined( MOTOR_LEFT_IN2) || !defined( MOTOR_RIGHT_EN) ||  !defined( MOTOR_RIGHT_IN1) || !defined( MOTOR_RIGHT_IN2) 
    #error All motor pins aren't defined!
#endif

#if !defined(SONAR_TRIG) || !defined(SONAR_ECHO)
    #error All sonar pins aren't defined!
#endif 

#ifndef OBSTACLE_MAX_DISTANCE
    #define OBSTACLE_MAX_DISTANCE 10 // centeimeter
#endif

#ifndef SPEED_MULTIPLE_FACTOR
    #define SPEED_MULTIPLE_FACTOR 0.0343 // speed of sound in air(cm/μs)
#endif

#ifndef OBSTACLE_DITECTION_DELAY
    #define OBSTACLE_DITECTION_DELAY 10000000 // μs
#endif


typedef unsigned long ul;

const int offsetA = 1;
const int offsetB = 1;

// Initializing motors.  The library will allow you to initialize as many
// motors as you have memory for.  If you are using functions like forward
// that take 2 motors as arguements you can either write new functions or
// call the function more than once.
L298N motor_right(MOTOR_RIGHT_EN, MOTOR_RIGHT_IN1, MOTOR_RIGHT_IN2);
L298N motor_left(MOTOR_LEFT_EN, MOTOR_LEFT_IN1, MOTOR_LEFT_IN2);

QTRSensors qtr;

#ifndef IR_SENSOR_COUNT
    #error IR_SENSOR_COUNT isn't defined
#endif

uint16_t sensorValues[IR_SENSOR_COUNT];
int threshold[IR_SENSOR_COUNT];

#ifndef kp
 #define kp 0
#endif

#ifndef kd 
 #define kd 0
#endif

#define Ki 0


uint8_t multiP = 1;
uint8_t multiI = 1;
uint8_t multiD = 1;
uint8_t Kpfinal;
uint8_t Kifinal;
uint8_t Kdfinal;
float Pvalue;
float Ivalue;
float Dvalue;

uint16_t position;
int P, D, I, previousError, PIDvalue, error;
int lsp, rsp;
int lfspeed = BASE_SPEED;

extern uint8_t ir_pins[];

// internal functions
// do not call them directly
void _robot_control();
void _PID_Linefollow(int error);
void _motor_drive(int left, int right);
void _checkObstacle();
bool _isOutOfTheLine();

// configures all the sensors
void configure() {
    qtr.setTypeAnalog();
    qtr.setSensorPins(ir_pins, IR_SENSOR_COUNT);

    pinMode(SONAR_TRIG, OUTPUT);
    pinMode(SONAR_ECHO, INPUT);

    delay(500);
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(
        LED_BUILTIN,
        HIGH);  // turn on Arduino's LED to indicate we are in calibration mode

    // analogRead() takes about 0.1 ms on an AVR.
    // 0.1 ms per sensor * 4 samples per sensor read (default) * 6 sensors
    // * 10 reads per calibrate() call = ~24 ms per calibrate() call.
    // Call calibrate() 400 times to make calibration take about 10 seconds.
    for (uint16_t i = 0; i < 200; i++) {
        qtr.calibrate();
    }
    digitalWrite(LED_BUILTIN, LOW);  // turn off Arduino's LED to indicate we
                                     // are through with calibration
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
        threshold[i] =
            (qtr.calibrationOn.minimum[i] + qtr.calibrationOn.maximum[i]) / 2;
    }

    delay(1000);
}

void run() {
    _robot_control();
    _checkObstacle();
}

void _robot_control() {
    // read calibrated sensor values and obtain a measure of the line position
    // from 0 to 4000 (for a white line, use readLineWhite() instead)
    position = qtr.readLineBlack(sensorValues);
    error = 2000 - position;
    while (_isOutOfTheLine()) {  // A case when the line follower leaves the line
        if (previousError > 0) {  // Turn left if the line was to the left
                                  // before
            _motor_drive(-BASE_SPEED, BASE_SPEED);
        } else {
            _motor_drive(BASE_SPEED, -BASE_SPEED);  // Else turn right
        }
        position = qtr.readLineBlack(sensorValues);
    }

    _PID_Linefollow(error);
    // _PID_Linefollow(error);
}

void _PID_Linefollow(int error) {
    P = error;
    I = I + error;
    D = error - previousError;

    Pvalue = (static_cast<float>(kp) / pow(10, multiP)) * P;
    Ivalue = (static_cast<float>(Ki) / pow(10, multiI)) * I;
    Dvalue = (static_cast<float>(kd) / pow(10, multiD)) * D;

    float PIDvalue = Pvalue + Ivalue + Dvalue;
    previousError = error;

    lsp = lfspeed - PIDvalue;
    rsp = lfspeed + PIDvalue;

    if (lsp > 255) {
        lsp = 255;
    }
    if (lsp < -255) {
        lsp = -255;
    }
    if (rsp > 255) {
        rsp = 255;
    }
    if (rsp < -255) {
        rsp = -255;
    }
    _motor_drive(lsp, rsp);
}

void _motor_drive(int left, int right) {
    motor_right.setSpeed(right);
    motor_left.setSpeed(left);

    if (right > 0) {
        motor_right.forward();
    } else {
        motor_right.backward();
    }

    if (left > 0) {
        motor_left.forward();
    } else {
        motor_left.backward();
    }
}

bool _isOutOfTheLine() {
    for(int i = 0; i < IR_SENSOR_COUNT; i++) 
        if(sensorValues[i] < IR_MAX_THRESHOLD) return false;
    return true;
}

void _checkObstacle() {
    digitalWrite(SONAR_TRIG, LOW);
    delayMicroseconds(2);
    
    digitalWrite(SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(SONAR_TRIG, LOW);

    ul duration = pulseIn(SONAR_ECHO, RISING, OBSTACLE_DITECTION_DELAY);
    float distance = (duration * SPEED_MULTIPLE_FACTOR) / 2; 
    if(distance <= OBSTACLE_MAX_DISTANCE){
        _motor_drive(0, 0);
    }
}
