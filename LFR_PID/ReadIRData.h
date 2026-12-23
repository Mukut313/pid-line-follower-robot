#pragma once

#include <Arduino.h>

#define LOG Serial.print
#define LOGLn Serial.println
#define SERIAL_BAUD 9600

#define ANALOG 0
#define DIGITAL 1

#ifndef READ_MODE
    #define READ_MODE DIGITAL
#endif

#if READ_MODE == ANALOG
    #define readPin analogRead
#else
    #define readPin digitalRead
#endif

#ifndef IR_SENSOR_COUNT
    #error IR_SENSOR_COUNT is not defined
#endif

#ifndef READ_DELAY
    #define READ_DELAY 0
#endif

extern uint8_t ir_pins[];

void configure() {
    for(int i = 0; i < IR_SENSOR_COUNT; i++)
        pinMode(ir_pins[i], INPUT);
    Serial.begin(SERIAL_BAUD);
}

void readData() {
    int i = 0;
    while (1){
        if(i + 1 == IR_SENSOR_COUNT){
            LOGLn(readPin(ir_pins[i]));
            break;
        }
        LOG(readPin(ir_pins[i++]));
    }
    delay(READ_DELAY);
}
