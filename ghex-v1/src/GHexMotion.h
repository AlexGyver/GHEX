#pragma once

#include <math.h>
#include <stdint.h>

// режим генератора походки
enum GHexMode : uint8_t {
    GHEX_STOP,
    GHEX_WALK,
    GHEX_TURN,
};

// состояния автомата движения
enum GHexState : uint8_t {
    GHEX_IDLE,
    GHEX_RUN,
    GHEX_STOPPING,
    GHEX_POSITION,
    GHEX_PREPARE,
};

// внешние параметры
struct GHexParams {
    uint8_t duty = 60;          // доля медленной опорной фазы, %
    int8_t turnDuty = 10;       // максимальная поправка доли опоры при повороте, проценты
    int16_t turnOffset = 20;    // смещение опорного угла при повороте, градусы
    uint16_t periodMs = 800;    // период одного оборота походки, мс
    int16_t sweep = 70;         // угол медленной опорной фазы, градусы
    int16_t blend = 20;         // сглаживание границ фаз, градусы
    int16_t standby = 10;       // опорное положение ноги, градусы
    uint16_t accel = 2;         // скорость изменения команды хода, 1/с
    uint16_t holdTimeMs = 500;  // задержка после торможения перед возвратом в stand, мс
    uint16_t parkSpeed = 800;   // максимальная скорость смены позы, градусы/с
    uint16_t parkAccel = 800;   // максимальное ускорение смены позы, градусы/с²
};

// планировщик выдаёт непрерывные углы в градусах, приводами управляет внешний слой
class GHexMotion {
   public:
    static const uint8_t LEGS = 6;
    GHexParams p;

    // команды движения и перехода в позу
    GHexMotion() { resetGait(); }

    void drive(int8_t forward, int8_t turn) {
        if (abs((int)turn) <= 10) turn = 0;
        if (abs((int)forward) <= 10 + abs((int)turn) / 3) forward = 0;

        _want = forward ? GHEX_WALK : (turn ? GHEX_TURN : GHEX_STOP);
        _power = (forward ? forward : turn) / 128.0f;
        _steerTarget = forward ? turn / 128.0f : 0;
        if (_want != GHEX_STOP) _posePending = false;
    }

    template <typename T>
    void pose(const T angles[LEGS], int8_t direction = 0) {
        drive(0, 0);
        for (uint8_t i = 0; i < LEGS; i++) _requestedPose[i] = angles[i];
        _requestedDirection = direction;
        _requestedStand = false;
        _posePending = true;
    }

    void stand(int8_t direction = 1) {
        drive(0, 0);
        _requestedDirection = direction;
        _requestedStand = true;
        _posePending = true;
    }

    // вызывать только после остановки двигателей и согласованного сброса энкодеров/ПИД
    template <typename T>
    void reset(const T angles[LEGS]) {
        for (uint8_t i = 0; i < LEGS; i++) _angles[i] = angles[i];
        resetGait();
        capturePose(_angles, 0);
        _posePending = false;
        _trackingStandby = false;
        _state = GHEX_IDLE;
        _holdTimer = 0;
    }

    void reset(int angle) {
        int angles[] = {angle, angle, angle, angle, angle, angle};
        reset(angles);
    }

    const float* step(float dt) {
        if (!isfinite(dt)) dt = 0;
        dt = clamp(dt, 0, 0.05f);
        transition();

        switch (_state) {
            case GHEX_RUN:
            case GHEX_STOPPING:
                if (_state == GHEX_RUN || fabsf(_speed) > 1e-5f) updateGait(dt, _state == GHEX_STOPPING);
                if (_state == GHEX_STOPPING && fabsf(_speed) <= 1e-5f) {
                    _speed = 0;
                    if (_posePending) applyPoseRequest();
                    else if ((_holdTimer += dt * 1000.0f) >= p.holdTimeMs) beginStand(GHEX_POSITION);
                }
                break;

            case GHEX_POSITION:
            case GHEX_PREPARE:
                if (updatePose(dt)) {
                    if (_posePending) applyPoseRequest();
                    else if (_want != GHEX_STOP) {
                        if (_state == GHEX_PREPARE) {
                            startGait();
                            _state = GHEX_RUN;
                        } else beginStand(GHEX_PREPARE);
                    } else _state = GHEX_IDLE;
                }
                break;

            case GHEX_IDLE:
                break;
        }
        return _angles;
    }

    float legDuty(uint8_t i) const {
        const float turn = _mode == GHEX_WALK ? side(i) * _steer * -p.turnDuty * 0.01f : 0;
        return clamp(p.duty * 0.01f + turn, 0.1f, 0.9f);
    }

    bool inStance(uint8_t i) const {
        const float lp = legPhase(i);
        const float phase = lp - floorf(lp);
        const float half = legDuty(i) * 0.5f;
        return phase < half || phase >= 1.0f - half;
    }

    // данные для внешнего контроллера и симулятора
    const float* angles() const { return _angles; }
    GHexState state() const { return _state; }
    GHexMode mode() const { return _mode; }
    float phase() const { return _phase; }
    float tripodShift() const { return _tripodShift; }
    float bias(uint8_t i) const { return _bias[i]; }
    float activeSweep() const { return p.sweep; }

   private:
    // непрерывные углы и смещения генератора
    float _angles[LEGS] = {};
    float _bias[LEGS] = {};
    int32_t _baseTurns[LEGS] = {};

    // накопленные обороты целочисленные, дробная фаза и скорости остаются float
    float _phase = 0;
    int32_t _turns = 0;
    float _tripodShift = 0;
    bool _starting = false;
    float _speed = 0;
    float _power = 0;
    float _steer = 0;
    float _steerTarget = 0;
    GHexMode _mode = GHEX_STOP;
    GHexMode _want = GHEX_STOP;

    // синхронное позиционирование smoothstep
    float _poseStart[LEGS] = {};
    float _poseGoal[LEGS] = {};
    float _poseElapsed = 0;
    float _poseDuration = 0;

    // отложенный запрос позы
    float _requestedPose[LEGS] = {};
    int8_t _requestedDirection = 0;
    bool _posePending = false;
    bool _requestedStand = false;
    bool _trackingStandby = true;

    GHexState _state = GHEX_IDLE;
    float _holdTimer = 0;  // мс, накапливается только после завершения торможения

    // геометрия, генератор походки, позиционирование и автомат
    static float clamp(float x, float lo, float hi) {
        return x < lo ? lo : x > hi ? hi
                                    : x;
    }

    static float approach(float x, float y, float delta) {
        return x + clamp(y - x, -delta, delta);
    }

    static int side(uint8_t i) { return i < 3 ? 1 : -1; }

    // выбираем ближайшее эквивалентное положение в заданном направлении

    static float nearest(float current, float target, int8_t direction = 0) {
        float result = target + 360.0f * roundf((current - target) / 360.0f);
        if (fabsf(result - current) < 0.01f) return result;
        if (direction > 0 && result < current) result += 360.0f;
        if (direction < 0 && result > current) result -= 360.0f;
        return result;
    }

    // медленная опорная дуга и быстрый перенос, blend сглаживает границы

    static float clockAngle(float phase, float duty, float sweep, float blend) {
        duty = clamp(duty, 0.1f, 0.9f);
        const float h = duty * 0.5f;
        const float slow = sweep / duty;
        const float fast = (360.0f - sweep) / (1.0f - duty);
        const float angle = phase < h ? slow * phase : phase < 1.0f - h ? sweep * 0.5f + fast * (phase - h)
                                                                        : 360.0f - sweep * 0.5f + slow * (phase - 1.0f + h);
        if (blend <= 0) return angle;

        const float maxWidth = fminf(duty, 1.0f - duty) * 0.9f;
        const float width = fminf(2.0f * blend / (slow + fast), maxWidth);
        if (width <= 0) return angle;
        const float half = width * 0.5f;

        if (fabsf(phase - h) < half) {
            const float x = phase - h;
            return sweep * 0.5f + slow * x + (fast - slow) * (x + half) * (x + half) / (2.0f * width);
        }
        if (fabsf(phase - (1.0f - h)) < half) {
            const float x = phase - (1.0f - h);
            return 360.0f - sweep * 0.5f + fast * x + (slow - fast) * (x + half) * (x + half) / (2.0f * width);
        }
        return angle;
    }

    int direction(uint8_t i) const { return _mode == GHEX_WALK ? 1 : side(i); }

    float legPhase(uint8_t i) const {
        return _phase - (1 - (i & 1)) * _tripodShift;
    }

    float reference(uint8_t i) const {
        const float lp = legPhase(i);
        const int32_t cycles = (int32_t)floorf(lp);
        const float local = clockAngle(lp - cycles, legDuty(i), p.sweep, p.blend);
        const int dir = direction(i);
        const int32_t revs = _baseTurns[i] + dir * (_turns + cycles);
        return revs * 360.0f + dir * local + _bias[i];
    }

    void resetGait() {
        _phase = 0;
        _turns = 0;
        _tripodShift = 0;
        _starting = false;
        _speed = _power = _steer = _steerTarget = 0;
        _mode = _want = GHEX_STOP;
        for (uint8_t i = 0; i < LEGS; i++) {
            _baseTurns[i] = (int32_t)roundf((_angles[i] - p.standby) / 360.0f);
            _bias[i] = _angles[i] - _baseTurns[i] * 360.0f;
        }
    }

    void startGait() {
        _mode = _want;
        _phase = 0;
        _turns = 0;
        _speed = 0;
        _tripodShift = 0;
        _starting = true;
        _steer = _steerTarget;
        for (uint8_t i = 0; i < LEGS; i++) {
            _baseTurns[i] = (int32_t)roundf((_angles[i] - p.standby) / 360.0f);
            _bias[i] = _angles[i] - _baseTurns[i] * 360.0f;
        }
    }

    // при смене walk/turn компенсируем целые обороты для непрерывности углов

    void handoff() {
        if (_starting || _want == GHEX_STOP || _want == _mode) return;
        const GHexMode oldMode = _mode;
        _mode = _want;
        for (uint8_t i = 0; i < LEGS; i++) {
            const int oldDir = oldMode == GHEX_WALK ? 1 : side(i);
            const float lp = legPhase(i);
            const int32_t cycles = (int32_t)floorf(lp);
            const float local = clockAngle(lp - cycles, legDuty(i), p.sweep, p.blend);
            const int deltaDir = oldDir - direction(i);
            _baseTurns[i] += deltaDir * (_turns + cycles) + (int32_t)roundf(deltaDir * local / 360.0f);
        }
    }

    void movePhase(float delta) {
        const float next = _phase + delta;
        const int32_t cycles = (int32_t)floorf(next);
        _phase = next - cycles;
        _turns += cycles;
    }

    // разрезаем шаг фазы на границе полупериода при переключении режима

    void advance(float delta) {
        if (fabsf(delta) < 1e-12f) return;
        if (_starting) {
            movePhase(delta);
            const float goal = delta > 0 ? 0.5f : -0.5f;
            _tripodShift = approach(_tripodShift, goal, fabsf(delta));
            if (fabsf(_tripodShift - goal) < 1e-6f) _starting = false;
            return;
        }
        if (_want == _mode || _want == GHEX_STOP) {
            movePhase(delta);
            return;
        }
        if (fabsf(_phase * 2 - roundf(_phase * 2)) < 1e-6f) handoff();
        if (_want == _mode) {
            movePhase(delta);
            return;
        }
        const float boundary = delta > 0 ? (floorf(_phase * 2) + 1) * 0.5f : (ceilf(_phase * 2) - 1) * 0.5f;
        const float first = boundary - _phase;
        if (fabsf(delta) >= fabsf(first)) {
            movePhase(first);
            handoff();
            delta -= first;
        }
        movePhase(delta);
    }

    void updateGait(float dt, bool braking) {
        _steer = approach(_steer, _steerTarget, 2 * dt);
        const bool pending = !braking && _want != _mode;
        float wanted = braking ? 0 : _power;
        if (pending) {
            const float direction = _speed != 0 ? _speed : _power;
            wanted = (direction < 0 ? -1.0f : 1.0f) * fabsf(_power);
        }
        _speed = approach(_speed, wanted, p.accel * dt);
        advance(_speed * dt / fmaxf(0.1f, p.periodMs * 0.001f));
        for (uint8_t i = 0; i < LEGS; i++) {
            const float turn = _mode == GHEX_WALK ? side(i) * _steer * -p.turnOffset : 0;
            _bias[i] = approach(_bias[i], p.standby + turn, 90 * dt);
            _angles[i] = reference(i);
        }
    }

    // все ноги используют один smoothstep с длительностью самой длинной траектории

    void capturePose(const float pose[LEGS], int8_t dir) {
        _poseElapsed = _poseDuration = 0;
        for (uint8_t i = 0; i < LEGS; i++) {
            _poseStart[i] = _angles[i];
            _poseGoal[i] = nearest(_angles[i], pose[i], dir);
            const float distance = fabsf(_poseGoal[i] - _poseStart[i]);
            if (distance < 0.01f) continue;
            const float duration = p.parkSpeed > 0 && p.parkAccel > 0 ? fmaxf(1.5f * distance / p.parkSpeed, sqrtf(6.0f * distance / p.parkAccel)) : INFINITY;
            _poseDuration = fmaxf(_poseDuration, duration);
        }
    }

    bool updatePose(float dt) {
        if (!isfinite(_poseDuration)) return false;
        _poseElapsed = fminf(_poseElapsed + dt, _poseDuration);
        const float t = _poseDuration > 0 ? _poseElapsed / _poseDuration : 1;
        const float ease = t * t * (3 - 2 * t);
        for (uint8_t i = 0; i < LEGS; i++) _angles[i] = _poseStart[i] + (_poseGoal[i] - _poseStart[i]) * ease;
        return t >= 1;
    }

    void beginPosition(const float pose[LEGS], GHexState state, bool tracking, int8_t direction = 0) {
        _trackingStandby = tracking;
        capturePose(pose, direction);
        _state = state;
    }

    void beginStand(GHexState state, int8_t direction = 0) {
        float angles[LEGS];
        for (uint8_t i = 0; i < LEGS; i++) angles[i] = p.standby;
        beginPosition(angles, state, true, direction);
    }

    void applyPoseRequest() {
        if (!_posePending) return;
        _posePending = false;
        if (_requestedStand) beginStand(GHEX_POSITION, _requestedDirection);
        else beginPosition(_requestedPose, GHEX_POSITION, false, _requestedDirection);
    }

    void beginStopping() {
        _holdTimer = 0;
        _state = GHEX_STOPPING;
    }

    // сначала разбираем команды, затем отдельно выполняем движение текущего состояния

    void transition() {
        const bool moving = _want != GHEX_STOP;
        if (_posePending) {
            if (_state == GHEX_IDLE) applyPoseRequest();
            else if (_state == GHEX_RUN) beginStopping();
            return;
        }
        if (moving) {
            if (_state == GHEX_IDLE) beginStand(GHEX_PREPARE);
            else if (_state == GHEX_STOPPING) _state = GHEX_RUN;
        } else if (_state == GHEX_RUN) {
            beginStopping();
        } else if (_state == GHEX_IDLE && _trackingStandby) {
            for (uint8_t i = 0; i < LEGS; i++) {
                if (fabsf(_poseGoal[i] - nearest(_poseGoal[i], p.standby)) > 0.01f) {
                    beginStand(GHEX_POSITION);
                    break;
                }
            }
        }
    }
};
