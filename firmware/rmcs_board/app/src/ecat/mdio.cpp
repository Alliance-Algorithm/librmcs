#include "firmware/rmcs_board/app/src/ecat/mdio.hpp"

#include <cstdint>

#include <hpm_esc_drv.h>
#include <hpm_esc_regs.h>
#include <hpm_soc.h>

#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::ecat {

Mdio::Status Mdio::poll(uint8_t address, uint8_t reg, uint16_t& value, bool write) {
    constexpr uint32_t timeout_quarter_us = 500 * 4;
    const auto now = timer::Timer::timestamp_quarter_us();
    if (phase_ == Phase::kIdle) {
        esc_enable_pdi_access_mii_management(HPM_ESC);
        phase_start_ = now;
        phase_ = Phase::kWaitForIdle;
    }
    const auto status = HPM_ESC->MII_MNG_CS;
    const bool busy = (status & ESC_MII_MNG_CS_BUSY_MASK) != 0;
    const bool pdi_has_access = (HPM_ESC->MIIM_PDI_ACC_STAT & ESC_MIIM_PDI_ACC_STAT_ACC_MASK) != 0;
    if (busy || !pdi_has_access) {
        if (now - phase_start_ < timeout_quarter_us)
            return Status::kPending;
        phase_ = Phase::kIdle;
        return Status::kFailed;
    }

    if (phase_ == Phase::kWaitForIdle) {
        HPM_ESC->PHY_ADDR = address;
        HPM_ESC->PHY_REG_ADDR = reg;
        auto command = status & ~ESC_MII_MNG_CS_CMD_MASK;
        if (write) {
            HPM_ESC->PHY_DATA = value;
            command |= ESC_MII_MNG_CS_WEN_MASK | ESC_MII_MNG_CS_CMD_SET(2);
        } else {
            command |= ESC_MII_MNG_CS_CMD_SET(1);
        }
        HPM_ESC->MII_MNG_CS = command;
        phase_start_ = now;
        phase_ = Phase::kWaitForCompletion;
        return Status::kPending;
    }

    phase_ = Phase::kIdle;
    if ((status & ESC_MII_MNG_CS_CMD_ERR_MASK) != 0)
        return Status::kFailed;
    if (!write) {
        if ((status & ESC_MII_MNG_CS_RD_ERR_MASK) != 0)
            return Status::kNoResponse;
        value = HPM_ESC->PHY_DATA;
    }
    return Status::kReady;
}

void Mdio::release_access() { esc_disable_pdi_access_mii_management(HPM_ESC); }

} // namespace librmcs::firmware::ecat
