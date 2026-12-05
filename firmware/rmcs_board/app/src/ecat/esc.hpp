#pragma once

#include <cstdint>

#include "board_app.hpp"
#include "firmware/rmcs_board/app/src/ecat/ethercat_hardware.hpp"

namespace librmcs::firmware::ecat {

class Esc {
public:
    bool poll_startup();
    void enable_links();
    bool stop_on_sync_manager_timeout();
    static bool sync_manager_timed_out() { return sync_manager_timed_out_; }
    static void service_eeprom();
    static void read(uint16_t address, void* data, uint16_t size);
    static void write(uint16_t address, const void* data, uint16_t size);

private:
    void stop_links();
    static void wait_for_sync_manager(uint16_t address, uint8_t expected);

    enum class Startup : uint8_t {
        kClock,
        kEeprom,
        kReferenceClock,
        kPhyReset,
        kPhyLinks,
        kCleanupMdio,
        kReady,
        kFailed,
    };

    EthercatHardware hardware_{board::kEthercatHardwareConfig};
    board::EthercatPhy phy_{board::kEthercatPhyConfig};
    Startup startup_ = Startup::kClock;
    uint32_t phase_start_ = 0;
    static inline bool sync_manager_timed_out_ = false;
};

} // namespace librmcs::firmware::ecat
