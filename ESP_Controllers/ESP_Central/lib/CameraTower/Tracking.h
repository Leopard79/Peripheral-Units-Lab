#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>

class Tracking {
public:
    Tracking(uint8_t stepPin, uint8_t dirPin, uint8_t enablePin);

    void begin();
    void update();

    void setTargetAngle(float targetAngle);
    void setMaxSpeed(float maxSpeed);
    void setAcceleration(float acceleration);

    float getCurrentAngle() const;
    float getTargetAngle() const;

};