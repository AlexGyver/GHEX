
#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "ghex_cfg.h"

class Shifters {
    enum Mask : uint32_t {
        Enc1A = 1UL << 1,
        Enc1B = 1UL << 2,
        Enc2A = 1UL << 3,
        Enc2B = 1UL << 4,
        Enc3A = 1UL << 5,
        Enc3B = 1UL << 6,

        Enc4A = 1UL << 9,
        Enc4B = 1UL << 10,
        Enc5A = 1UL << 11,
        Enc5B = 1UL << 12,
        Enc6A = 1UL << 13,
        Enc6B = 1UL << 14,

        Hall0 = 1UL << 17,
        Hall1 = 1UL << 18,
        Hall2 = 1UL << 19,
        Hall3 = 1UL << 20,
        Hall4 = 1UL << 21,
        Hall5 = 1UL << 22,
    };

    static constexpr int8_t encRev[] = {1, 1, 1, 0, 0, 0};

    static constexpr uint32_t hallBits = Hall0 | Hall1 | Hall2 | Hall3 | Hall4 | Hall5;

    static constexpr uint32_t hallMask[] = {
        Hall0,
        Hall1,
        Hall2,
        Hall3,
        Hall4,
        Hall5,
    };

    static constexpr uint32_t encBits = Enc1A | Enc1B | Enc2A | Enc2B | Enc3A | Enc3B |
                                        Enc4A | Enc4B | Enc5A | Enc5B | Enc6A | Enc6B;

    static constexpr uint32_t encMask[][2] = {
        {Enc1A, Enc1B},
        {Enc2A, Enc2B},
        {Enc3A, Enc3B},
        {Enc4A, Enc4B},
        {Enc5A, Enc5B},
        {Enc6A, Enc6B},
    };

   public:
    void init() {
        pinMode(GHEX_CS, OUTPUT);
        digitalWrite(GHEX_CS, HIGH);
        _spi.begin(GHEX_CLK, GHEX_MISO, GHEX_MOSI, -1);
        _spi.beginTransaction(SPISettings(GHEX_SPI_FREQ, MSBFIRST, SPI_MODE1));
    }

    void update() {
        uint32_t r = read();
        if (r == _prev) return;

        portENTER_CRITICAL(&_mux);

        if ((r & encBits) != (_prev & encBits)) {
            for (int i = 0; i < 6; ++i) {
                bool p0 = _prev & encMask[i][0];
                bool p1 = _prev & encMask[i][1];
                bool r0 = r & encMask[i][0];
                bool r1 = r & encMask[i][1];

                if (p0 ^ p1 ^ r0 ^ r1) (p1 ^ r0 ^ encRev[i]) ? ++_counters[i] : --_counters[i];
            }
        }

        if ((r & hallBits) != (_prev & hallBits)) {
            _hall = 0;
            for (int i = 0; i < 6; ++i) {
                if (!(r & hallMask[i])) _hall |= 1U << i;
            }
        }

        _prev = r;
        portEXIT_CRITICAL(&_mux);
    }

    struct State {
        int32_t counters[6];
        uint8_t hall;

        bool getHall(int i) {
            return hall & (1 << i);
        }
    };

    State getState() const {
        State result;

        portENTER_CRITICAL(&_mux);
        memcpy(result.counters, _counters, sizeof(_counters));
        result.hall = _hall;
        portEXIT_CRITICAL(&_mux);

        return result;
    }

    int32_t getCounter(int i) const {
        portENTER_CRITICAL(&_mux);
        int32_t result = _counters[i];
        portEXIT_CRITICAL(&_mux);
        return result;
    }

    void setCounter(int i, int32_t v) {
        portENTER_CRITICAL(&_mux);
        _counters[i] = v;
        portEXIT_CRITICAL(&_mux);
    }

    void addCounter(int i, int32_t v) {
        if (!v) return;
        portENTER_CRITICAL(&_mux);
        _counters[i] += v;
        portEXIT_CRITICAL(&_mux);
    }

    void setCounters(int32_t v) {
        portENTER_CRITICAL(&_mux);
        for (int i = 0; i < 6; ++i) {
            _counters[i] = v;
        }
        portEXIT_CRITICAL(&_mux);
    }

    bool getHall(int i) const {
        portENTER_CRITICAL(&_mux);
        bool result = _hall & (1U << i);
        portEXIT_CRITICAL(&_mux);
        return result;
    }

   private:
    uint32_t read() {
        uint32_t res = 0;

        gpio_set_level((gpio_num_t)GHEX_CS, 1);
        _spi.transferBytes(nullptr, (uint8_t*)&res, 3);
        gpio_set_level((gpio_num_t)GHEX_CS, 0);

        return res;
    }

    SPIClass _spi{HSPI};

    uint32_t _prev = 0;
    int32_t _counters[6] = {};
    uint8_t _hall = 0;

    mutable portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
};
