#define SERIAL_BAUD 9600

#define BASE_SPEED 230
#define MOTOR_LEFT_EN 3    // pwm or analog
#define MOTOR_LEFT_IN1 9   // digital
#define MOTOR_LEFT_IN2 8   // digital
#define MOTOR_RIGHT_EN 5   // pwm or analog
#define MOTOR_RIGHT_IN1 7  // digital
#define MOTOR_RIGHT_IN2 6  // digital

#define SONAR_TRIG 11                      // digital
#define SONAR_ECHO 10                      // pwm or analog
#define OBSTACLE_MAX_DISTANCE 10           // cm
#define SPEED_MULTIPLE_FACTOR 0.0343       // speed of sound in air(cm/μs)
#define OBSTACLE_DITECTION_DELAY 10000000  // μs

#define kp 3.1416
#define kd 1.2255

// #define IR_SENSOR_COUNT 5     // uncomment for analog only
// #define IR_MAX_THRESHOLD 980  // uncomment for analog only

#include "LFR_PID_DIGITAL.h" // change it to LFR_PID_ANALOG.h for analog
uint8_t ir_pins[] = {A4, A3, A2, A1, A0}; // pwm or analog

void setup() { configure(); }

void loop() { run(); }
