#pragma once

#include <cstdint>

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

    static void release_access();

private:
    enum class Phase : uint8_t { kIdle, kWaitForIdle, kWaitForCompletion };

    Status poll(uint8_t address, uint8_t reg, uint16_t& value, bool write);

    uint32_t phase_start_ = 0;
    Phase phase_ = Phase::kIdle;
};

} // namespace librmcs::firmware::ecat
