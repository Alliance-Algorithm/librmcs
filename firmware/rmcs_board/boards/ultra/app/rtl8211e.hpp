#pragma once

#include <array>
#include <bit>
#include <cstdint>

#include <hpm_common.h>
#include <hpm_ioc_regs.h>

#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::board {

// Separate from the ESC bus (PA30/PA31) and its PE0 reset.
class Rtl8211e {
public:
    void init() {
        kReset.configure_controller();
        kReset.set_active(true);
        kReset.configure_as_output();
        kReset.configure_ioc_function(IOC_PAD_FUNC_CTL_LOOP_BACK_SET(1));
        kData.configure_controller();
        kData.configure_as_input();
        kData.configure_ioc_function();
        kClock.configure_controller();
        kClock.write_pin(false);
        kClock.configure_as_output();
        kClock.configure_ioc_function();
        wait_us(50000);
    }

    // One edge per call. Never spin or mask interrupts during ESC operation.
    void poll() {
        if (static_cast<int32_t>(timer::Timer::timestamp_quarter_us() - deadline_) < 0)
            return;
        if (resetting_) {
            snapshot_.reset_levels = kReset.read_pin() ? 1U : 0U;
            kReset.configure_as_input(); // Release via R24.
            resetting_ = false;
            wait_us(50000);
            return;
        }
        if (bit_ == 0 && !high_ && index_ == 0)
            snapshot_.reset_levels = (snapshot_.reset_levels & 1U) | (kReset.read_pin() ? 2U : 0U);
        if (!high_) {
            kClock.write_pin(false);
            if (bit_ == 64) {
                finish_read();
                return;
            }
            if (bit_ < 46) {
                // 32 ones, ST=01, OP=10, PHYAD, REGAD (MSB first).
                const uint32_t header = 0x1800U | (address_ << 5U) | kRegisters[index_];
                kData.write_pin(bit_ < 32 || ((header >> (45U - bit_)) & 1U) != 0);
                if (bit_ == 0)
                    kData.configure_as_output();
            } else if (bit_ == 46) {
                kData.configure_as_input();
            }
            high_ = true;
        } else {
            // Sample after the previous rising edge's full data-valid interval.
            if (bit_ == 47)
                ack_ = !kData.read_pin();
            if (bit_ >= 48)
                value_ = (value_ << 1U) | static_cast<uint32_t>(kData.read_pin());
            kClock.write_pin(true);
            high_ = false;
            ++bit_;
        }
        wait_us(1);
    }

private:
    static constexpr auto kReset = make_gpio_pin<gpiom_soc_gpio0, 'B', 25, false>();
    static constexpr auto kClock = make_gpio_pin<gpiom_soc_gpio0, 'F', 0>();
    static constexpr auto kData = make_gpio_pin<gpiom_soc_gpio0, 'F', 1>();
    // ID, BMCR, BMSR twice, ANAR, ANLPAR, GBCR, GBSR, PHYSR, ANER, PHYCR, LDPSR.
    static constexpr std::array<uint32_t, 13> kRegisters{2, 3, 0, 1, 1, 4, 5, 9, 10, 17, 6, 16, 27};

    void wait_us(uint32_t us) { deadline_ = timer::Timer::timestamp_quarter_us() + (us * 4U); }

    void finish_read() {
        bit_ = 0;
        raw_[index_] = value_;
        value_ = 0;
        if (ack_)
            ack_mask_ |= 1U << index_;
        if (++index_ < kRegisters.size()) {
            wait_us(1);
            return;
        }
        // Publish a complete sweep for a non-halting JTAG system bus read.
        snapshot_.address = address_;
        snapshot_.ack_mask = ack_mask_;
        for (uint32_t i = 0; i < kRegisters.size(); ++i)
            snapshot_.regs[i] = raw_[i];
        snapshot_.sweeps = snapshot_.sweeps + 1U;
        const bool found =
            (ack_mask_ & 3U) == 3U && raw_[0] == 0x001cU && (raw_[1] & 0xfff0U) == 0xc910U;
        const uint32_t mask = 1U << address_;
        snapshot_.responders =
            found ? (snapshot_.responders | mask) : (snapshot_.responders & ~mask);
        if (scanning_ || !found) {
            if (address_ == 0 && snapshot_.responders != 0 && !first_scan_) {
                scanning_ = false;
                const auto unicast = snapshot_.responders & ~1U;
                address_ = unicast == 0 ? 0U : static_cast<uint32_t>(std::countr_zero(unicast));
            } else {
                if (address_ == 0)
                    first_scan_ = false;
                address_ = (address_ + 1U) & 31U;
            }
        }
        index_ = 0;
        ack_mask_ = 0;
        wait_us(!scanning_ && found ? 500000U : 10000U);
    }

    // Bit n in ack_mask corresponds to kRegisters[n]. Address zero is broadcast.
    // reset_levels bits 0 and 1 sample PB25 while asserted and released, respectively.
    struct Snapshot {
        uint32_t sweeps;
        uint32_t address;
        uint32_t ack_mask;
        uint32_t regs[kRegisters.size()];
        uint32_t responders;
        uint32_t reset_levels;
    };
    ATTR_PLACE_AT_NONCACHEABLE_BSS inline static volatile Snapshot snapshot_{};
    std::array<uint32_t, kRegisters.size()> raw_{};
    uint32_t deadline_ = 0;
    uint32_t address_ = 1;
    uint32_t index_ = 0;
    uint32_t bit_ = 0;
    uint32_t value_ = 0;
    uint32_t ack_mask_ = 0;
    bool first_scan_ = true;
    bool scanning_ = true;
    bool resetting_ = true;
    bool high_ = false;
    bool ack_ = false;
};

inline constinit Rtl8211e rtl8211e;

} // namespace librmcs::firmware::board
