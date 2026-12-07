#pragma once

class PIreg {
   public:
    static float Kp;
    static float Ki;
    static float Kd;
    float integral = 0;
    long setpoint = 0;

    int compute(long input, int feedforward, float dt) {
        long error = setpoint - input;
        float nextIntegral = integral + error * Ki * dt;
        float output = feedforward + error * Kp + nextIntegral;

        // if ((nextIntegral > 0 && error < 0) || (nextIntegral < 0 && error > 0)) nextIntegral = 0;

        if (!((output > 512 && error > 0) || (output < -512 && error < 0))) {
            integral = nextIntegral;
        }

        return output;
    }
};

inline float PIreg::Kp = 0;
inline float PIreg::Ki = 0;