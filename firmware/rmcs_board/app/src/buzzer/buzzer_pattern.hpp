#pragma once

#include <atomic>
#include <cstdint>

namespace librmcs::firmware::buzzer {

class BuzzerPattern {
public:
    void uplink_buffer_full() { uplink_full_ticks_.store(kOverflowMs, std::memory_order::relaxed); }

    void downlink_buffer_full() {
        downlink_full_ticks_.store(kOverflowMs, std::memory_order::relaxed);
    }

    bool update(uint32_t tick) {
        const bool uplink_full = consume_tick(uplink_full_ticks_);
        const bool downlink_full = consume_tick(downlink_full_ticks_);
        if (pattern_ == Pattern::kStartup && tick <= kStartupMs)
            return true;

        Pattern next = Pattern::kNormal;
        if (uplink_full && downlink_full)
            next = Pattern::kBothFull;
        else if (uplink_full)
            next = Pattern::kUplinkFull;
        else if (downlink_full)
            next = Pattern::kDownlinkFull;
        if (next != pattern_) {
            pattern_ = next;
            pattern_start_ = tick;
            pattern_finished_ = false;
        }

        return !pattern_finished_ && pattern_sounds(tick - pattern_start_);
    }

private:
    enum class Pattern : uint8_t { kStartup, kNormal, kUplinkFull, kDownlinkFull, kBothFull };

    bool pattern_sounds(uint32_t elapsed) {
        switch (pattern_) {
        case Pattern::kStartup: return true;
        case Pattern::kNormal:
            if (elapsed < kNormalDelayMs)
                return false;
            elapsed -= kNormalDelayMs;
            pattern_finished_ = elapsed >= (3 * kSlotMs) - kShortMs;
            return !pattern_finished_ && sounds_in_group(elapsed, 3);
        case Pattern::kUplinkFull:
            pattern_finished_ = elapsed >= kUplinkToneMs;
            return !pattern_finished_;
        case Pattern::kDownlinkFull:
        case Pattern::kBothFull: {
            const uint32_t phase = elapsed % kAlarmPeriodMs;
            const uint32_t count = pattern_ == Pattern::kDownlinkFull ? 4U : 5U;
            return phase >= kShortMs && sounds_in_group(phase - kShortMs, count);
        }
        }
        return false;
    }

    static bool sounds_in_group(uint32_t phase, uint32_t count) {
        return phase / kSlotMs < count && phase % kSlotMs < kShortMs;
    }

    static bool consume_tick(std::atomic<uint32_t>& ticks) {
        for (auto remaining = ticks.load(std::memory_order::relaxed); remaining != 0;) {
            if (ticks.compare_exchange_weak(remaining, remaining - 1, std::memory_order::relaxed))
                return true;
        }
        return false;
    }

    static constexpr uint32_t kStartupMs = 120;
    static constexpr uint32_t kShortMs = 80;
    static constexpr uint32_t kSlotMs = 2 * kShortMs;
    static constexpr uint32_t kNormalDelayMs = 1'000;
    static constexpr uint32_t kUplinkToneMs = 1'000;
    static constexpr uint32_t kAlarmPeriodMs = 1'000;
    static constexpr uint32_t kOverflowMs = 5'000;

    std::atomic<uint32_t> uplink_full_ticks_{0};
    std::atomic<uint32_t> downlink_full_ticks_{0};
    uint32_t pattern_start_ = 0;
    Pattern pattern_ = Pattern::kStartup;
    bool pattern_finished_ = false;
};

} // namespace librmcs::firmware::buzzer
