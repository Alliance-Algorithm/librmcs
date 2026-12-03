#pragma once

#include <cstdint>

#include "ethercat_phy.hpp"

namespace librmcs::firmware::ecat {

class Esc {
public:
    bool poll_startup();
    static void service_eeprom();
    static void read(uint16_t address, void* data, uint16_t size);
    static void write(uint16_t address, const void* data, uint16_t size);

private:
    enum class Startup : uint8_t { kClock, kEeprom, kReferenceClock, kPhyReset, kReady, kFailed };

    board::EthercatPhy phy_;
    Startup startup_ = Startup::kClock;
    uint32_t phase_start_ = 0;
};

} // namespace librmcs::firmware::ecat
