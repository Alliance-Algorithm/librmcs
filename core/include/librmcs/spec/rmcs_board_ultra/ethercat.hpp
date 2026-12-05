#pragma once

#include <cstdint>

namespace librmcs::spec::rmcs_board_ultra {

struct EthercatIdentity {
    // Private engineering identity. Do not use as a production ETG Vendor ID.
    static constexpr uint32_t kVendorId = 0;
    static constexpr uint32_t kProductCode = 0x554c5452;
    static constexpr uint32_t kRevision = 1;
    static constexpr char kName[] = "RMCS Board Ultra";
};

} // namespace librmcs::spec::rmcs_board_ultra
