
#pragma once
#include "Shifters.h"
#include "driver/gptimer.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace ShifterRunner {

struct Stats {
    uint32_t samples;
    uint32_t missedTicks;
    uint32_t lastExecutionUs;
    uint32_t lastIntervalUs;
};

inline Shifters* _shifters = nullptr;
inline gptimer_handle_t _timer = nullptr;
inline TaskHandle_t _task = nullptr;

inline Stats _stats = {};
inline portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

inline bool onTimer(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
    if (!_task) return false;

    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(_task, &wake);

    return wake == pdTRUE;
}

inline void task(void*) {
    uint64_t lastStart = 0;

    for (;;) {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint64_t start = esp_timer_get_time();

        uint32_t interval = lastStart ? start - lastStart : 0;
        lastStart = start;

        _shifters->update();

        uint32_t elapsed = esp_timer_get_time() - start;

        portENTER_CRITICAL(&_mux);
        ++_stats.samples;
        if (ticks > 1) _stats.missedTicks += ticks - 1;
        _stats.lastExecutionUs = elapsed;
        _stats.lastIntervalUs = interval;
        portEXIT_CRITICAL(&_mux);
    }
}

inline bool begin(Shifters& shifters, uint32_t periodUs = 17) {
    if (_timer || _task || periodUs == 0) return false;

    _shifters = &shifters;
    _stats = {};

    gptimer_config_t timerConfig = {};
    timerConfig.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timerConfig.direction = GPTIMER_COUNT_UP;
    timerConfig.resolution_hz = 1000000;

    if (gptimer_new_timer(&timerConfig, &_timer) != ESP_OK)
        return false;

    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = onTimer;

    if (gptimer_register_event_callbacks(_timer, &callbacks, nullptr) != ESP_OK)
        return false;

    gptimer_alarm_config_t alarmConfig = {};
    alarmConfig.alarm_count = periodUs;
    alarmConfig.reload_count = 0;
    alarmConfig.flags.auto_reload_on_alarm = true;

    if (gptimer_set_alarm_action(_timer, &alarmConfig) != ESP_OK)
        return false;

    if (gptimer_enable(_timer) != ESP_OK)
        return false;

    if (xTaskCreatePinnedToCore(task, "shifter", 4096, nullptr, 2, &_task, 1) != pdPASS) {
        _task = nullptr;
        return false;
    }

    if (gptimer_start(_timer) != ESP_OK)
        return false;

    return true;
}

inline Stats stats() {
    Stats result;

    portENTER_CRITICAL(&_mux);
    result = _stats;
    portEXIT_CRITICAL(&_mux);

    return result;
}

}  // namespace ShifterRunner
