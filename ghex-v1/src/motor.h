#pragma once
#include <Arduino.h>

class Motor {
   public:
    static constexpr uint8_t res = 9;
    static constexpr int16_t maxDuty = (1 << res) - 1;
    static constexpr uint16_t freq = 500;

    Motor(uint8_t a, uint8_t b) : _a(a), _b(b) {}

    void init() {
        analogWriteFrequency(_a, freq);
        analogWriteFrequency(_b, freq);
        analogWriteResolution(_a, res);
        analogWriteResolution(_b, res);
        coast();
    }

    void reverse(bool rev) {
        _rev = rev;
    }

    void enable() {
        _en = true;
    }

    void disable() {
        coast();
        _en = false;
    }

    void coast() {
        analogWrite(_a, 0);
        analogWrite(_b, 0);
        _duty = 0;
    }

    void brake() {
        analogWrite(_a, maxDuty);
        analogWrite(_b, maxDuty);
        _duty = 0;
    }

    int16_t getSpeed() {
        return _duty;
    }

    void setSpeed(int16_t duty) {
        if (!_en) return;
        _duty = duty;
        if (duty == 0) {
            brake();
        } else {
            bool dir = (duty > 0) ^ _rev;
            if (duty < 0) duty = -duty;
            if (duty > maxDuty) duty = maxDuty;

            analogWrite(dir ? _a : _b, maxDuty);
            analogWrite(dir ? _b : _a, maxDuty - duty);
        }
    }

   private:
    int16_t _duty = 0;
    uint8_t _a, _b;
    bool _rev = false;
    bool _en = true;
};
