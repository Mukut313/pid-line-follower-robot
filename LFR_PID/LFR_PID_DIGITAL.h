#pragma once

#include <Arduino.h>

#ifndef SERIAL_BAUD
    #define SERIAL_BAUD 9600
#endif

#if !defined(MOTOR_LEFT_EN) || !defined(MOTOR_LEFT_IN1) || !defined( MOTOR_LEFT_IN2) || !defined( MOTOR_RIGHT_EN) ||  !defined( MOTOR_RIGHT_IN1) || !defined( MOTOR_RIGHT_IN2) 
    #error All motor pins aren't defined!
#endif

#if !defined(SONAR_TRIG) || !defined(SONAR_ECHO)
    #error All sonar pins aren't defined!
#endif 

#ifndef OBSTACLE_MAX_DISTANCE
    #define OBSTACLE_MAX_DISTANCE 10 // cm
#endif

#ifndef SPEED_MULTIPLE_FACTOR
    #define SPEED_MULTIPLE_FACTOR 0.0343 // speed of sound in air(cm/μs)
#endif

#ifndef OBSTACLE_DITECTION_DELAY
    #define OBSTACLE_DITECTION_DELAY 10000000 // μs
#endif

extern uint8_t ir_pins[];

void wheel(int lm, int rm);
int readSensor();
void stop();
void line_follow();

int s[5] = {0, 0, 0, 0, 0};
int i, lastSensor, lastError;
int uturn = -100;
int base_L = -120;
int base_R = -120;

#ifndef kp
    #define kp 3.1416 
#endif

#ifndef kd
    #define kd 1.2255 
#endif

void configure() {
    // motor pins
    pinMode(MOTOR_LEFT_IN1, OUTPUT);
    pinMode(MOTOR_LEFT_IN2, OUTPUT);
    pinMode(MOTOR_RIGHT_IN1, OUTPUT);
    pinMode(MOTOR_RIGHT_IN2, OUTPUT);
    pinMode(MOTOR_LEFT_EN, OUTPUT);
    pinMode(MOTOR_RIGHT_EN, OUTPUT);

    // ir pins
    pinMode(ir_pins[0], INPUT);
    pinMode(ir_pins[1], INPUT);
    pinMode(ir_pins[2], INPUT);
    pinMode(ir_pins[3], INPUT);
    pinMode(ir_pins[4], INPUT);

    // setting sonar pins
    pinMode(SONAR_TRIG, OUTPUT);
    pinMode(SONAR_ECHO, INPUT);

    lastSensor = 0;
    lastError = 0;

    Serial.begin(SERIAL_BAUD);
    stop();
}

void run() {
    // calculating disntance using the sonar sensor
    digitalWrite(SONAR_TRIG, LOW);
    delayMicroseconds(2);

    digitalWrite(SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(SONAR_TRIG, LOW);

    unsigned long duration = pulseIn(SONAR_ECHO, RISING, OBSTACLE_DITECTION_DELAY);
    unsigned int distance = (duration * SPEED_MULTIPLE_FACTOR) / 2;

    Serial.print("Distance: ");
    Serial.print(distance);
    Serial.println(" cm");

    if (distance < OBSTACLE_MAX_DISTANCE) {
        stop();
        Serial.println("Obstacle detected! Motors stopped.");
    } else {
        line_follow();
    }
};

void wheel(int lm, int rm) {
    if (lm == 0) {
        digitalWrite(MOTOR_RIGHT_IN1, HIGH);
        digitalWrite(MOTOR_RIGHT_IN2, HIGH);
    }
    if (lm > 0) {
        digitalWrite(MOTOR_RIGHT_IN1, HIGH);
        digitalWrite(MOTOR_RIGHT_IN2, LOW);
    } else if (lm < 0) {
        digitalWrite(MOTOR_RIGHT_IN1, LOW);
        digitalWrite(MOTOR_RIGHT_IN2, HIGH);
    }

    if (rm == 0) {
        digitalWrite(MOTOR_LEFT_IN1, HIGH);
        digitalWrite(MOTOR_LEFT_IN2, HIGH);
    }
    if (rm > 0) {
        digitalWrite(MOTOR_LEFT_IN1, HIGH);
        digitalWrite(MOTOR_LEFT_IN2, LOW);
    } else if (rm < 0) {
        digitalWrite(MOTOR_LEFT_IN1, LOW);
        digitalWrite(MOTOR_LEFT_IN2, HIGH);
    }
    
    if (lm > 254) lm = 254;
    if (lm < -254) lm = -254;
    if (rm > 254) rm = 254;
    if (rm < -254) rm = -254;

    analogWrite(MOTOR_LEFT_EN, abs(rm));
    analogWrite(MOTOR_RIGHT_EN, abs(lm));
}

int readSensor() {
    s[0] = digitalRead(ir_pins[0]);
    s[1] = digitalRead(ir_pins[1]);
    s[2] = digitalRead(ir_pins[2]);
    s[3] = digitalRead(ir_pins[3]);
    s[4] = digitalRead(ir_pins[4]);
    s[0] = 1 - s[0];
    s[1] = 1 - s[1];
    s[2] = 1 - s[2];
    s[3] = 1 - s[3];
    s[4] = 1 - s[4];
    int error, sum;
    sum = s[0] + s[1] + s[2] + s[3] + s[4];
    if (sum != 0) {
        error =
            (s[0] * 10 + s[1] * 20 + s[2] * 30 + s[3] * 40 + s[4] * 50) / sum -
            30;
    } else {
        error = 420;
    }

    if (s[0] == 1)
        lastSensor = 1;

    else if (s[4] == 1)
        lastSensor = 2;
    return error;
}

void stop() {
    analogWrite(MOTOR_LEFT_EN, 0);
    analogWrite(MOTOR_RIGHT_EN, 0);
}

void line_follow() {
    int error, corr;
    float p, d;
    error = readSensor();
    if (error == 420) {
        if (lastSensor == 1)
            wheel(-uturn, uturn);
        else if (lastSensor == 2)
            wheel(uturn, -uturn);
    } else {
        p = kp * error;
        d = kd * (error - lastError);
        corr = p + d;
        wheel(base_L + corr, base_R - corr);
        if ((error - lastError) != 0) delay(5);
        lastError = error;
    }
}
