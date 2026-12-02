#pragma once

#include <cstdint>

namespace librmcs::firmware::board {

class EthercatPhy {
public:
    static bool start_clock();
    static void disconnect_links();
    static void release_reset();
    static bool configure_links();

private:
    static void configure_pins();
    static bool start_reference_clock();
    static bool has_phy(uint8_t address);
    static bool disable_phy1_broadcast();
    static bool configure_phy(uint8_t address);
    static bool access_mdio(uint8_t address, uint8_t reg, uint16_t& value, bool write);
    static bool wait_mdio_idle(uint32_t start);
};

} // namespace librmcs::firmware::board
