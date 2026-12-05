#pragma once

#include <cstdint>
#include <span>

#include <hpm_clock_drv.h>
#include <hpm_sysctl_drv.h>

#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"
#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"

namespace librmcs::firmware::ecat {

class EthercatHardware {
public:
    struct PinMux {
        uint32_t pad;
        uint32_t function;
    };

    struct ReferenceClock {
        PinMux pin;
        uintptr_t timer_base;
        uint8_t channel;
        sysctl_resource_t resource;
        clock_node_t node;
        clock_name_t clock;
    };

    struct LinkSignal {
        uint8_t control;
        bool invert;
    };

    struct Config {
        std::span<const PinMux> pins;
        ReferenceClock reference_clock;
        GpioPin phy_reset;
        LinkSignal port0_link;
        LinkSignal port1_link;
        uint8_t phy_address_offset;
    };

    explicit constexpr EthercatHardware(const Config& config)
        : config_(config) {}

    StartupStatus poll_clocks();
    void set_links(bool port0_ready, bool port1_ready) const;
    void set_phy_reset(bool asserted) const;

private:
    enum class ClockPhase : uint8_t { kStart, kEnableResources, kSwitchClocks, kReady, kFailed };

    void request_clock_resources() const;
    bool clock_nodes_busy() const;
    void set_clock_dividers() const;
    void configure_esc() const;
    bool start_reference_clock() const;

    const Config& config_;
    uint32_t clock_start_ = 0;
    ClockPhase clock_phase_ = ClockPhase::kStart;
};

} // namespace librmcs::firmware::ecat
