#ifndef EMBEDDED_HAL_HPP
#define EMBEDDED_HAL_HPP

#include <cstdint>
#include "ring_buffer.hpp"
#include "dsp_anomaly.hpp"

enum class SafeOutputState {
    NOMINAL,
    WARN_LED,
    SAFE_CUTOFF_RELAY
};

struct EmbeddedTelemetryStats {
    uint32_t irq_samples_rx = 0;
    uint32_t dropped_or_invalid_rx = 0;
    uint32_t watchdog_feed_count = 0;
    uint32_t fault_latches = 0;
    SafeOutputState output_state = SafeOutputState::NOMINAL;
};

class EmbeddedHalBridge {
public:
    void feedWatchdog(EmbeddedTelemetryStats& stats) {
        // On STM32F446RE: HAL_IWDG_Refresh(&hiwdg)
        ++stats.watchdog_feed_count;
    }

    void applySafeOutput(SystemState state, EmbeddedTelemetryStats& stats) {
        if (state == SystemState::SENSOR_FAULT || state == SystemState::FAULT_CAPTURED) {
            stats.output_state = SafeOutputState::SAFE_CUTOFF_RELAY;
            ++stats.fault_latches;
        } else if (state == SystemState::WARNING) {
            if (stats.output_state != SafeOutputState::SAFE_CUTOFF_RELAY) {
                stats.output_state = SafeOutputState::WARN_LED;
            }
        } else if (stats.output_state == SafeOutputState::WARN_LED) {
            stats.output_state = SafeOutputState::NOMINAL;
        }
    }

    template <std::size_t Cap>
    void onDmaIrqSample(const SensorSample& sample,
                        RingBuffer<SensorSample, Cap>& ring,
                        EmbeddedTelemetryStats& stats) {
        ++stats.irq_samples_rx;
        if (!sample.valid) {
            ++stats.dropped_or_invalid_rx;
        }
        ring.push(sample);
    }
};

#endif