#include <iostream>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <chrono>
#include <vector>
#include <cstdint>
#include "ring_buffer.hpp"
#include "dsp_anomaly.hpp"
#include "embedded_hal.hpp"

constexpr std::size_t SAMPLE_RATE_HZ = 200;
constexpr std::size_t BUFFER_SIZE = 128;
constexpr std::size_t POST_TRIGGER_SAMPLES = 40;

enum class FaultMode {
    NORMAL,
    IMPULSE_SHOCK,
    BEARING_DRIFT,
    THERMAL_SPIKE,
    SENSOR_DROPOUT
};

float pseudoNoise(std::size_t step, std::size_t ch) {
    uint32_t x = static_cast<uint32_t>(step * 1103515245u + ch * 12345u + 7u);
    x ^= (x >> 13);
    x *= 1274126177u;
    x ^= (x >> 16);
    float norm = static_cast<float>(x & 0xFFFFu) / 32768.0f - 1.0f;
    return norm * 0.04f;
}

SensorSample generateSample(std::size_t step, FaultMode mode) {
    SensorSample s{};
    s.timestamp_us = step * (1000000ULL / SAMPLE_RATE_HZ);
    float t = static_cast<float>(step) / SAMPLE_RATE_HZ;

    float base_vib = 0.15f * std::sin(2.0f * 3.1415926f * 25.0f * t);
    s.ax = base_vib + pseudoNoise(step, 1);
    s.ay = 0.8f * base_vib + pseudoNoise(step, 2);
    s.az = 9.81f + 0.05f * std::cos(2.0f * 3.1415926f * 50.0f * t) + pseudoNoise(step, 3);
    s.temp_c = 36.5f + 0.002f * t + 0.5f * pseudoNoise(step, 4);
    s.valid = true;

    if (mode == FaultMode::IMPULSE_SHOCK && step >= 150 && step <= 152) {
        s.ax += 5.2f;
        s.ay -= 4.1f;
    } else if (mode == FaultMode::BEARING_DRIFT && step >= 120) {
        float growth = 0.025f * (step - 120);
        s.ax += growth * std::sin(2.0f * 3.1415926f * 75.0f * t);
    } else if (mode == FaultMode::THERMAL_SPIKE && step >= 100) {
        s.temp_c += 0.35f * (step - 100);
    } else if (mode == FaultMode::SENSOR_DROPOUT && step == 160) {
        s.valid = false;
        s.ax = NAN;
    }

    return s;
}

void dumpForensicsCsv(const char* filename,
                      const RingBuffer<SensorSample, BUFFER_SIZE>& preBuf,
                      const std::vector<SensorSample>& postBuf) {
    std::ofstream out(filename);
    if (!out.is_open()) return;
    out << "phase,timestamp_us,ax,ay,az,temp_c,valid\n";
    for (std::size_t i = 0; i < preBuf.size(); ++i) {
        const auto& s = preBuf.getOrdered(i);
        out << "pre," << s.timestamp_us << "," << s.ax << "," << s.ay << ","
            << s.az << "," << s.temp_c << "," << (s.valid ? 1 : 0) << "\n";
    }
    for (const auto& s : postBuf) {
        out << "post," << s.timestamp_us << "," << s.ax << "," << s.ay << ","
            << s.az << "," << s.temp_c << "," << (s.valid ? 1 : 0) << "\n";
    }
}

const char* relayToStr(SafeOutputState state) {
    switch (state) {
        case SafeOutputState::SAFE_CUTOFF_RELAY: return "CUTOFF";
        case SafeOutputState::WARN_LED: return "WARN";
        case SafeOutputState::NOMINAL:
        default: return "NOMINAL";
    }
}

void runScenario(const char* label, FaultMode mode, const char* csv_name) {
    RingBuffer<SensorSample, BUFFER_SIZE> preBuf;
    ForensicsAnalyzer analyzer(static_cast<float>(SAMPLE_RATE_HZ));
    EmbeddedHalBridge hal;
    EmbeddedTelemetryStats hal_stats{};

    bool triggered = false;
    bool snapshot_saved = false;
    std::size_t post_remaining = 0;
    std::vector<SensorSample> postSnapshot;
    postSnapshot.reserve(POST_TRIGGER_SAMPLES);

    double max_step_us = 0.0;
    std::size_t trigger_step = 0;
    std::size_t trigger_count = 0;
    FeatureVector trigger_fv{};

    for (std::size_t step = 0; step < 250; ++step) {
        SensorSample sample = generateSample(step, mode);

        auto t0 = std::chrono::high_resolution_clock::now();
        hal.onDmaIrqSample(sample, preBuf, hal_stats);
        FeatureVector fv = analyzer.compute(preBuf);
        SystemState st = analyzer.updateState(fv);
        hal.applySafeOutput(st, hal_stats);
        if (hal_stats.output_state != SafeOutputState::SAFE_CUTOFF_RELAY) {
            hal.feedWatchdog(hal_stats);
        }
        auto t1 = std::chrono::high_resolution_clock::now();

        double dt_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        if (dt_us > max_step_us) max_step_us = dt_us;

        bool is_fault = (st == SystemState::FAULT_CAPTURED || st == SystemState::SENSOR_FAULT);
        if (is_fault) {
            ++trigger_count;
            if (!triggered) {
                triggered = true;
                trigger_step = step;
                trigger_fv = fv;
            }
            // Refresh post-trigger window on first trigger or subsequent fault burst
            if (post_remaining == 0 && !snapshot_saved) {
                post_remaining = POST_TRIGGER_SAMPLES;
                postSnapshot.clear();
            }
        } else if (triggered && post_remaining > 0) {
            postSnapshot.push_back(sample);
            --post_remaining;
            if (post_remaining == 0 && !snapshot_saved && csv_name != nullptr) {
                dumpForensicsCsv(csv_name, preBuf, postSnapshot);
                snapshot_saved = true;
            }
        }
    }

    if (triggered && !snapshot_saved && csv_name != nullptr) {
        dumpForensicsCsv(csv_name, preBuf, postSnapshot);
    }

    std::cout << "[" << label << "] "
              << "Triggered=" << (triggered ? "YES" : "NO")
              << " (triggers=" << trigger_count << ")"
              << " at step=" << trigger_step
              << " | score=" << std::fixed << std::setprecision(2) << trigger_fv.anomaly_score
              << " | crest=" << trigger_fv.crest_factor
              << " | dT/dt=" << trigger_fv.dtemp_dt_c_per_s
              << " | pre=" << preBuf.size()
              << " | post=" << postSnapshot.size()
              << " | max_us=" << std::setprecision(1) << max_step_us
              << " | latches=" << hal_stats.fault_latches
              << " | wdg=" << hal_stats.watchdog_feed_count
              << " | relay=" << relayToStr(hal_stats.output_state) << "\n";
}

int main() {
    runScenario("NORMAL", FaultMode::NORMAL, nullptr);
    runScenario("IMPULSE_SHOCK", FaultMode::IMPULSE_SHOCK, "shock_event.csv");
    runScenario("BEARING_DRIFT", FaultMode::BEARING_DRIFT, "drift_event.csv");
    runScenario("THERMAL_SPIKE", FaultMode::THERMAL_SPIKE, "thermal_event.csv");
    runScenario("SENSOR_DROPOUT", FaultMode::SENSOR_DROPOUT, "dropout_event.csv");
    return 0;
}