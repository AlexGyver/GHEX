#include <Arduino.h>
#include <GTimer.h>

#include "ghex_cfg.h"

struct Config {
    float Kp = 1.7;
    float Ki = 0.0;
    float Kd = 0.09;
} cfg;

enum class Mode {
    Idle,
    Walk,
    Duty,
    Manual,
} mode;

#include "motor.h"
Motor motors[] = {
    {GHEX_M1A, GHEX_M1B},
    {GHEX_M2A, GHEX_M2B},
    {GHEX_M3A, GHEX_M3B},
    {GHEX_M4A, GHEX_M4B},
    {GHEX_M5A, GHEX_M5B},
    {GHEX_M6A, GHEX_M6B},
};

#include <uPID.h>
uPIDfast<D_INPUT | I_SATURATE, float, long> pids[6];

#include "ShifterRunner.h"
Shifters shf;

#include "GHexMotion.h"
GHexMotion motion;

// MARK: func
struct Keyval {
    Keyval(int res = 50) {
        s.reserve(res);
    }

    template <typename T>
    Keyval& add(const char* k, T v) {
        s += k;
        s += ':';
        s += v;
        s += '\n';
        return *this;
    }

    String s;
};

void updatePID() {
    for (auto& pid : pids) {
        pid.setKp(cfg.Kp);
        pid.setKi(cfg.Ki);
        pid.setKd(cfg.Kd);
    }
}

void calibrateHall() {
    bool ok[6] = {};
    while (true) {
        bool end = true;
        auto s = shf.getState();
        for (int i = 0; i < 6; i++) {
            if (ok[i]) continue;
            if (s.getHall(i)) {
                ok[i] = 1;
                motors[i].brake();
            } else {
                end = false;
                motors[i].setSpeed(-hall_pwm);
            }
        }
        if (end) break;
        delay(20);
    }

    shf.setCounters(0);
    motion.reset(home_deg);
}

void calibrate() {
    int speeds[] = {-min_pwm, -min_pwm, -min_pwm, -min_pwm, -min_pwm, -min_pwm};
    auto last = shf.getState();

    while (true) {
        bool end = true;
        auto s = shf.getState();
        for (int i = 0; i < 6; i++) {
            if (speeds[i]) {                                                         // мотор ещё не откалиброван
                if (last.counters[i] <= s.counters[i] && speeds[i]-- <= -max_pwm) {  // не двигались, разгоняемся до предела
                    speeds[i] = 0;                                                   // на пределе завершаем калибровку
                }
                last.counters[i] = s.counters[i];
                end = false;
            }
            motors[i].setSpeed(speeds[i]);
        }
        if (end) break;
        delay(20);
    }

    shf.setCounters(0);
    motion.reset(home_deg);
}

// MARK: setup

void setup() {
    Serial.begin(9600);

    for (int i = 0; i < 6; i++) {
        motors[i].init();
        motors[i].reverse(motRev[i]);
    }

    shf.init();
    ShifterRunner::begin(shf, 60);

    for (auto& pid : pids) {
        pid.setDt(PID_PRD);
        pid.outMax = Motor::maxDuty;
        pid.outMin = -Motor::maxDuty;
    }
    updatePID();
}

// MARK: loop

void loop() {
    static uint32_t lastCmd;

    if (Serial.available()) {
        lastCmd = millis();

        static int8_t driveX = 0;
        static String key, val;
        static uint8_t state = 0;  // 0 - ключ, 1 - значение, 2 - готово

        if (state == 2) {
            key = String();
            val = String();
            state = 0;
        }

        while (Serial.available() && state != 2) {
            char c = Serial.read();

            if (c == ':' && state == 0) {
                state = 1;
            } else if (c == '\n' && state == 1) {
                state = 2;
            } else {
                if (state == 0) key += c;
                else val += c;
            }
        }

        if (state == 2) {
            long iv = val.toInt();
            float fv = val.toFloat();

            if (key.startsWith("raw") && key[3] >= '0' && key[3] <= '5') {
                int i = key[3] - '0';
                motors[i].setSpeed(iv);
            } else if (key.startsWith("pos") && key[3] >= '0' && key[3] <= '5') {
                int i = key[3] - '0';
                pids[i].setpoint = iv;
            } else if (key.startsWith("poses")) {
                for (auto& pid : pids) pid.setpoint = iv;
            } else if (key == "P") {
                cfg.Kp = fv;
                updatePID();
            } else if (key == "I") {
                cfg.Ki = fv;
                updatePID();
            } else if (key == "D") {
                cfg.Kd = fv;
                updatePID();
            } else if (key == "periodMs") {
                motion.p.periodMs = iv;
            } else if (key == "duty") {
                motion.p.duty = iv;
            } else if (key == "sweep") {
                motion.p.sweep = iv;
            } else if (key == "blend") {
                motion.p.blend = iv;
            } else if (key == "standby") {
                motion.p.standby = iv;
            } else if (key == "turnDuty") {
                motion.p.turnDuty = iv;
            } else if (key == "turnOffset") {
                motion.p.turnOffset = iv;
            } else if (key == "disable") {
                for (Motor& m : motors) m.coast();
            } else if (key == "driveX") {
                driveX = iv;
            } else if (key == "driveY") {
                motion.drive(iv, driveX);
            } else if (key == "reset") {
                shf.setCounters(0);
            } else if (key == "stand") {
                motion.stand();
            } else if (key == "lie") {
                motion.pose((const int[6]){-100, -100, -100, -100, -100, -100}, -1);
            } else if (key == "walk_mode") {
                mode = Mode::Idle;
                if (iv) {
                    mode = Mode::Walk;
                    int angles[6];
                    auto r = shf.getState();
                    for (int i = 0; i < 6; i++) {
                        angles[i] = r.counters[i] * (360.0f / GHEX_ENC_CPR) + home_deg;
                    }
                    motion.reset(angles);
                }
            } else if (key == "duty_mode") {
                mode = Mode::Idle;
                if (iv) mode = Mode::Duty;
            } else if (key == "manual_mode") {
                mode = Mode::Idle;
                if (iv) {
                    mode = Mode::Manual;
                    auto r = shf.getState();
                    for (int i = 0; i < 6; i++) {
                        r.counters[i] %= GHEX_ENC_CPR;
                        pids[i].setpoint = r.counters[i];
                        shf.setCounter(i, r.counters[i]);
                    }
                }
            } else if (key == "calibrate") {
                calibrate();
            } else if (key == "calibrateH") {
                calibrateHall();
            } else if (key == "update") {
                Keyval kv;
                kv.add("P", cfg.Kp)
                    .add("I", cfg.Ki)
                    .add("D", cfg.Kd)
                    .add("periodMs", motion.p.periodMs)
                    .add("duty", motion.p.duty)
                    .add("sweep", motion.p.sweep)
                    .add("blend", motion.p.blend)
                    .add("standby", motion.p.standby)
                    .add("turnDuty", motion.p.turnDuty)
                    .add("turnOffset", motion.p.turnOffset);

                Serial.print(kv.s);
            }
        }
    }

    EVERY16_MS(GHEX_HALL_TIME / 5) {
        static int32_t starts[6];
        static bool hallsF[6];
        auto r = shf.getState();

        for (uint8_t i = 0; i < 6; i++) {
            bool hall = r.getHall(i);

            if (hall && !hallsF[i]) {
                hallsF[i] = true;
                starts[i] = r.counters[i];
            }

            if (!hall && hallsF[i]) {
                hallsF[i] = false;
                int32_t diff = r.counters[i] - starts[i];
                if (abs(diff) < GHEX_HALL_ZONE / 2 || abs(diff) > GHEX_HALL_ZONE * 3 / 2) continue;

                int32_t error = (starts[i] + diff / 2) % GHEX_ENC_CPR;
                if (error > GHEX_ENC_CPR / 2) error -= GHEX_ENC_CPR;
                if (error < -GHEX_ENC_CPR / 2) error += GHEX_ENC_CPR;

                shf.addCounter(i, -error / 4);
            }

            // if (hall && !hallsF[i]) {
            //     int32_t error = r.counters[i] % GHEX_ENC_CPR;
            //     if (error > GHEX_ENC_CPR / 2) error -= GHEX_ENC_CPR;
            //     if (error < -GHEX_ENC_CPR / 2) error += GHEX_ENC_CPR;
            //     shf.addCounter(i, -error / 1);
            // }

            // hallsF[i] = hall;
        }
    }

    EVERY16_MS(PID_PRD) {
        if (mode == Mode::Manual || mode == Mode::Walk) {
            auto r = shf.getState();

            for (int i = 0; i < 6; i++) {
                int duty = 0;
                // if (abs(pids[i].setpoint - r.counters[i]) > ticks_deadzone) {
                duty = pids[i].compute(r.counters[i]);
                // }
                motors[i].setSpeed(duty);
            }
        }
    }

    EVERY16_MS(MOTION_PRD) {
        enum class BlockState {
            None,
            WaitLock,
            WaitPause,
        };
        static uTimer16<millis> timers[6] = {};
        static BlockState states[6] = {};

        if (mode == Mode::Walk) {
            const float* angles = motion.step(MOTION_PRD / 1000.0f);

            for (uint8_t i = 0; i < 6; i++) {
                long setp = (angles[i] - home_deg) * (GHEX_ENC_CPR / 360.0f);
                long prev = pids[i].getPrevInput();
                bool error = abs(prev - setp) > GHEX_ENC_CPR * 0.5;

                switch (states[i]) {
                    case BlockState::None:
                        if (error) {
                            timers[i].start();
                            states[i] = BlockState::WaitLock;
                        }
                        break;
                    case BlockState::WaitLock:
                        if (error) {
                            if (timers[i].timeout(700)) {
                                timers[i].start();
                                motors[i].disable();
                                states[i] = BlockState::WaitPause;
                            }
                        } else {
                            states[i] = BlockState::None;
                        }
                        break;
                    case BlockState::WaitPause:
                        if (timers[i].timeout(1000)) {
                            long error = setp - shf.getCounter(i);
                            long shift = ((error + (error >= 0 ? GHEX_ENC_CPR / 2 : -GHEX_ENC_CPR / 2)) / GHEX_ENC_CPR) * GHEX_ENC_CPR;

                            motors[i].enable();
                            shf.addCounter(i, shift);
                            states[i] = BlockState::None;
                        }
                        break;
                }

                pids[i].setpoint = setp;
            }
        }
    }

    EVERY16_MS(500) {
        if (millis() - lastCmd < 5000) {
            static bool log;
            log = !log;

            auto r = shf.getState();

            // лог чередуется чтобы не переполнять буфер сериал
            if (log) {
                for (int i = 0; i < 6; i++) {
                    Serial.print("enc");
                    Serial.print(i);
                    Serial.print(':');
                    Serial.print(r.counters[i]);
                    Serial.println();
                }
            } else {
                for (int i = 0; i < 6; i++) {
                    Serial.print("pwm");
                    Serial.print(i);
                    Serial.print(':');
                    Serial.print(motors[i].getSpeed());
                    Serial.println();
                }

                String halls("halls:");
                halls.reserve(20);
                for (int i = 0; i < 6; i++) {
                    halls += r.getHall(i);
                    halls += ' ';
                }
                Serial.println(halls);

                Serial.print("vbat:");
                Serial.println(analogReadMilliVolts(GHEX_VSENS) * (GHEX_DIV_R1 + GHEX_DIV_R2) / GHEX_DIV_R2 / 1000.0f);
            }
        }
    }
}