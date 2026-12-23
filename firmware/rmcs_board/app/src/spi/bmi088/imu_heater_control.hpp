#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

#include <librmcs/data/datas.hpp>

namespace librmcs::firmware::board {

class ImuHeaterControl {
public:
    enum class State : uint8_t { kWaitingForSample, kWarming, kStable, kFault };

    static constexpr uint32_t kControlPeriodQuarterUs = 100'000U * 4U;

    bool check_timeout(uint32_t now, const std::optional<data::ImuTemperatureDataView>& sample) {
        if (state_ == State::kFault)
            return true;
        if (!sample || !is_sample_fresh(now, *sample)) {
            if (state_ == State::kWaitingForSample)
                return false;
            stop_on_fault();
            return true;
        }
        return false;
    }

    float update(uint32_t now, const std::optional<data::ImuTemperatureDataView>& sample) {
        if (check_timeout(now, sample) || !sample || !is_sample_fresh(now, *sample))
            return 0.0F;

        const float temperature = decode_celsius(sample->raw_register_value);
        if (sample->raw_register_value == kFloatingBusValue || temperature < kMinValidCelsius)
            return handle_invalid_sample();
        if (temperature >= kMaxCelsius)
            return stop_on_fault();
        consecutive_invalid_samples_ = 0;

        const float error = kTargetCelsius - temperature;
        update_stability(now, error);

        const float proportional = kProportionalGain * error;
        if (error < -kStableBandCelsius) {
            integral_ = std::max(0.0F, integral_ + (kIntegralGainPerUpdate * error));
            return 0.0F;
        }

        const float next_integral =
            std::clamp(integral_ + (kIntegralGainPerUpdate * error), 0.0F, kMaxDuty);
        if (error < 0.0F || proportional + next_integral <= kMaxDuty)
            integral_ = next_integral;

        return std::clamp(proportional + integral_, 0.0F, kMaxDuty);
    }

    State state() const { return state_; }

private:
    static constexpr float kTargetCelsius = 50.0F;
    static constexpr float kMaxCelsius = 55.0F;
    static constexpr float kMinValidCelsius = -40.0F;
    static constexpr float kMaxDuty = 1.0F;
    static constexpr float kStableBandCelsius = 0.5F;
    static constexpr float kProportionalGain = 0.25F;
    static constexpr float kIntegralGainPerUpdate = 0.006F;
    static constexpr uint16_t kFloatingBusValue = 0xFFFFU;
    static constexpr uint8_t kMaxConsecutiveInvalidSamples = 3U;
    static constexpr uint32_t kSampleTimeoutQuarterUs = 250'000U * 4U;
    static constexpr uint32_t kStableDurationQuarterUs = 10'000'000U * 4U;

    static bool is_sample_fresh(uint32_t now, const data::ImuTemperatureDataView& sample) {
        return now - sample.timestamp_quarter_us < kSampleTimeoutQuarterUs;
    }

    static float decode_celsius(uint16_t raw) {
        // TEMP_MSB and TEMP_LSB contain a left-aligned signed 11-bit value.
        const auto code = static_cast<int32_t>(static_cast<uint32_t>(raw) >> 5U);
        const int32_t steps = code >= 1024 ? code - 2048 : code;
        return 23.0F + (0.125F * static_cast<float>(steps));
    }

    void update_stability(uint32_t now, float error) {
        if (error < -kStableBandCelsius || error > kStableBandCelsius) {
            in_band_since_.reset();
            state_ = State::kWarming;
        } else if (!in_band_since_) {
            in_band_since_ = now;
            state_ = State::kWarming;
        } else if (now - *in_band_since_ >= kStableDurationQuarterUs) {
            state_ = State::kStable;
        }
    }

    float handle_invalid_sample() {
        in_band_since_.reset();
        integral_ = 0.0F;
        if (state_ == State::kStable)
            state_ = State::kWarming;
        if (++consecutive_invalid_samples_ >= kMaxConsecutiveInvalidSamples)
            return stop_on_fault();
        return 0.0F;
    }

    float stop_on_fault() {
        state_ = State::kFault;
        in_band_since_.reset();
        integral_ = 0.0F;
        return 0.0F;
    }

    std::optional<uint32_t> in_band_since_;
    float integral_ = 0.0F;
    uint8_t consecutive_invalid_samples_ = 0;
    State state_ = State::kWaitingForSample;
};

} // namespace librmcs::firmware::board
