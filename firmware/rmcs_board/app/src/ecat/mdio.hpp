#pragma once

#include <cstdint>

#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"

namespace librmcs::firmware::ecat {

class Mdio {
public:
    enum class Status : uint8_t { kPending, kReady, kNoResponse, kFailed };

    Status poll_read(uint8_t address, uint8_t reg, uint16_t& value) {
        return poll(address, reg, value, false);
    }

    Status poll_write(uint8_t address, uint8_t reg, uint16_t value) {
        return poll(address, reg, value, true);
    }

    StartupStatus poll_release_access();
    bool try_release_access();

private:
    static constexpr uint32_t kTimeoutQuarterUs = 500 * 4;
    enum class Phase : uint8_t { kIdle, kWaitForIdle, kWaitForCompletion, kWaitForRelease };

    Status poll(uint8_t address, uint8_t reg, uint16_t& value, bool write);
    static bool pdi_has_access();

    uint32_t phase_start_ = 0;
    Phase phase_ = Phase::kIdle;
};

} // namespace librmcs::firmware::ecat
