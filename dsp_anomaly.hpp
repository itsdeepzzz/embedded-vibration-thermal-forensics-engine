#ifndef DSP_ANOMALY_HPP
#define DSP_ANOMALY_HPP

#include <cmath>
#include <cstddef>
#include "ring_buffer.hpp"

struct FeatureVector {
    float rms_vib;
    float peak_vib;
    float crest_factor;
    float temp_c;
    float dtemp_dt_c_per_s;
    float anomaly_score;
    bool sensor_fault;
};

enum class SystemState {
    NORMAL,
    WARNING,
    FAULT_CAPTURED,
    SENSOR_FAULT
};

class ForensicsAnalyzer {
public:
    ForensicsAnalyzer(float sample_rate_hz)
        : fs_(sample_rate_hz), prev_temp_(0.0f), has_prev_temp_(false) {}

    template <std::size_t Cap>
    FeatureVector compute(const RingBuffer<SensorSample, Cap>& buf) {
        FeatureVector fv{};
        std::size_t n = buf.size();
        if (n == 0) return fv;
        
        float sum_sq = 0.0f;
        float peak = 0.0f;
        std::size_t valid_count = 0;

        for (std::size_t i = 0; i < n; ++i) {
            const SensorSample& s = buf.getOrdered(i);
            if (!s.valid || std::isnan(s.ax) || std::isnan(s.ay) || std::isnan(s.az) || std::isnan(s.temp_c)) {
                fv.sensor_fault = true;
                continue;
            }
            // Dynamic acceleration magnitude (subtracting ~9.81g static gravity approx)
            float mag = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
            float dyn = std::fabs(mag - 9.81f);
            sum_sq += dyn * dyn;
            if (dyn > peak) peak = dyn;
            ++valid_count;
        }

        if (valid_count == 0) {
            fv.sensor_fault = true;
            return fv;
        }

        const SensorSample& latest = buf.getOrdered(n - 1);
        fv.rms_vib = std::sqrt(sum_sq / static_cast<float>(valid_count));
        fv.peak_vib = peak;
        fv.crest_factor = (fv.rms_vib > 1e-5f) ? (fv.peak_vib / fv.rms_vib) : 0.0f;
        fv.temp_c = latest.temp_c;

        if (!has_prev_temp_) {
            prev_temp_ = latest.temp_c;
            has_prev_temp_ = true;
            fv.dtemp_dt_c_per_s = 0.0f;
        } else {
            fv.dtemp_dt_c_per_s = (latest.temp_c - prev_temp_) * fs_;
            prev_temp_ = latest.temp_c;
        }

        // Normalized feature deviations + learned/tuned weights (ML-style linear risk score)
        float z_rms = (fv.rms_vib - 0.16f) / 0.12f;
        float z_crest = (fv.crest_factor - 2.5f) / 1.5f;
        float z_dtemp = (std::fabs(fv.dtemp_dt_c_per_s) - 0.5f) / 1.0f;

        if (z_rms < 0.0f) z_rms = 0.0f;
        if (z_crest < 0.0f) z_crest = 0.0f;
        if (z_dtemp < 0.0f) z_dtemp = 0.0f;

        // Weighted anomaly score (0.0 = nominal, > 1.0 = warning, >= 2.2 = fault)
        fv.anomaly_score = 0.45f * z_rms + 0.35f * z_crest + 0.20f * z_dtemp;
        return fv;
    }

    SystemState updateState(const FeatureVector& fv) const {
        if (fv.sensor_fault) return SystemState::SENSOR_FAULT;
        if (fv.anomaly_score >= 2.2f) return SystemState::FAULT_CAPTURED;
        if (fv.anomaly_score >= 1.1f) return SystemState::WARNING;
        return SystemState::NORMAL;
    }

private:
    float fs_;
    float prev_temp_;
    bool has_prev_temp_;
};

#endif