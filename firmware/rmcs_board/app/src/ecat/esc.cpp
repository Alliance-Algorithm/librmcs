#include "firmware/rmcs_board/app/src/ecat/esc.hpp"

#include <cstddef>
#include <cstdint>

#include <hpm_clock_drv.h>
#include <hpm_csr_drv.h>
#include <hpm_esc_drv.h>
#include <hpm_esc_regs.h>
#include <hpm_soc.h>

extern "C" {
#include <esc.h>
}

#include "board_app.hpp"
#include "firmware/rmcs_board/app/src/ecat/sii.hpp"
#include "firmware/rmcs_board/app/src/ecat/startup_status.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::ecat {

bool Esc::poll_startup() {
    using timer::Timer;
    constexpr uint32_t eeprom_timeout_quarter_us = 20'000 * 4;
    const auto elapsed = Timer::timestamp_quarter_us() - phase_start_;
    switch (startup_) {
    case Startup::kClock:
        switch (hardware_.poll_clocks()) {
        case StartupStatus::kPending: break;
        case StartupStatus::kReady:
            hardware_.set_links(false, false);
            startup_ = Startup::kEeprom;
            phase_start_ = Timer::timestamp_quarter_us();
            break;
        case StartupStatus::kFailed: startup_ = Startup::kFailed; break;
        }
        break;
    case Startup::kEeprom:
        service_eeprom();
        if ((HPM_ESC->ESC_DL_STAT & ESC_ESC_DL_STAT_EPLC_MASK) != 0) {
            startup_ = Startup::kReferenceClock;
            phase_start_ = Timer::timestamp_quarter_us();
        } else if (elapsed >= eeprom_timeout_quarter_us) {
            startup_ = Startup::kFailed;
        }
        break;
    case Startup::kReferenceClock:
        if (elapsed >= board::kEthercatReferenceClockSettleQuarterUs) {
            hardware_.set_phy_reset(false);
            startup_ = Startup::kPhyReset;
            phase_start_ = Timer::timestamp_quarter_us();
        }
        break;
    case Startup::kPhyReset:
        if (elapsed >= board::kEthercatPhyStartupQuarterUs)
            startup_ = Startup::kPhyLinks;
        break;
    case Startup::kPhyLinks:
        switch (phy_.poll_startup()) {
        case StartupStatus::kPending: break;
        case StartupStatus::kReady: {
            const auto dl_status = HPM_ESC->ESC_DL_STAT;
            if ((dl_status & ESC_ESC_DL_STAT_EPLC_MASK) == 0) {
                stop_links();
                startup_ = Startup::kFailed;
                break;
            }
            // SOES checks this PDI-ready bit before entering its unbounded startup wait.
            ESCvar.DLstatus = dl_status;
            startup_ = Startup::kReady;
            break;
        }
        case StartupStatus::kFailed:
            stop_links();
            startup_ = Startup::kCleanupMdio;
            break;
        }
        break;
    case Startup::kCleanupMdio:
        // With the PHY held in reset, continue polling for the pending MDIO handoff.
        if (phy_.try_release_mdio_access())
            startup_ = Startup::kFailed;
        break;
    case Startup::kReady:
    case Startup::kFailed: break;
    }
    return startup_ == Startup::kReady;
}

void Esc::enable_links() { hardware_.set_links(phy_.port0_ready(), phy_.port1_ready()); }

void Esc::stop_links() {
    hardware_.set_links(false, false);
    hardware_.set_phy_reset(true);
}

bool Esc::stop_on_sync_manager_timeout() {
    if (!sync_manager_timed_out_)
        return false;

    ESCvar.App.state = APPSTATE_IDLE;
    ESCvar.MBXrun = 0;
    ESCvar.ALerror = ALERR_SLAVENEEDSCOLDSTART;
    ESCvar.ALstatus = ESCinit | ESCerror;
    const uint16_t error = ESCvar.ALerror;
    const uint16_t status = ESCvar.ALstatus;
    write(ESCREG_ALERROR, &error, sizeof(error));
    write(ESCREG_ALSTATUS, &status, sizeof(status));
    stop_links();
    startup_ = Startup::kFailed;
    return true;
}

void Esc::service_eeprom() {
    constexpr auto image = Sii::make_image<board::EthercatIdentity>();
    if (sync_manager_timed_out_
        || (HPM_ESC->EEPROM_CTRL_STAT & ESC_EEPROM_CTRL_STAT_BUSY_MASK) == 0)
        return;

    const auto command = static_cast<esc_eeprom_cmd_t>(esc_get_eeprom_cmd(HPM_ESC));
    bool error = false;
    switch (command) {
    case esc_eeprom_reload_cmd:
        // Station alias and enhanced-link flags are all zero in our SII.
        esc_write_eeprom_data(HPM_ESC, 0);
        break;
    case esc_eeprom_read_cmd: {
        constexpr size_t words_per_read = sizeof(uint64_t) / sizeof(uint16_t);
        const auto offset = esc_get_eeprom_word_address(HPM_ESC);
        if (offset > image.size() - words_per_read) {
            error = true;
            break;
        }

        uint64_t data = 0;
        for (size_t i = 0; i < words_per_read; ++i)
            data |= static_cast<uint64_t>(image[offset + i]) << (16U * i);
        HPM_ESC->EEPROM_DATA = data;
        break;
    }
    default: error = true; break; // Read-only SII.
    }
    esc_eeprom_emulation_ack(HPM_ESC, command, error, false);
}

void Esc::read(uint16_t address, void* data, uint16_t size) {
    // The PDI bus requires aligned 32-bit transactions even for byte registers.
    auto* destination = static_cast<uint8_t*>(data);
    for (uint32_t current = address; current < static_cast<uint32_t>(address) + size;) {
        const uint32_t aligned = current & ~3U;
        const auto word = *reinterpret_cast<const volatile uint32_t*>(HPM_ESC_BASE + aligned);
        do {
            *destination++ = static_cast<uint8_t>(word >> (8U * (current++ - aligned)));
        } while (current - aligned < 4 && current < static_cast<uint32_t>(address) + size);
    }
    ESCvar.ALevent = HPM_ESC->AL_EVT_REQ;
}

void Esc::write(uint16_t address, const void* data, uint16_t size) {
    const auto* source = static_cast<const uint8_t*>(data);
    const auto end = static_cast<uint32_t>(address) + size;
    for (uint32_t current = address; current < end;) {
        const uint32_t aligned = current & ~3U;
        auto* target = reinterpret_cast<volatile uint32_t*>(HPM_ESC_BASE + aligned);
        uint32_t word = current == aligned && end - current >= 4 ? 0 : *target;
        do {
            const auto shift = 8U * (current++ - aligned);
            word = (word & ~(0xffU << shift)) | (static_cast<uint32_t>(*source++) << shift);
        } while (current - aligned < 4 && current < end);
        *target = word;
    }
    ESCvar.ALevent = HPM_ESC->AL_EVT_REQ;

    constexpr uint16_t sm_stride = ESCREG_SM1 - ESCREG_SM0;
    constexpr uint16_t last_sm_pdi = ESCREG_SM3 + (ESCREG_SM0PDI - ESCREG_SM0);
    if (size == 1 && address >= ESCREG_SM0PDI && address <= last_sm_pdi
        && (address - ESCREG_SM0PDI) % sm_stride == 0) {
        wait_for_sync_manager(address, *static_cast<const uint8_t*>(data) & ESCREG_SMENABLE_BIT);
    }
}

void Esc::wait_for_sync_manager(uint16_t address, uint8_t expected) {
    constexpr uint32_t timeout_us = 500;
    const auto start = hpm_csr_get_core_cycle();
    const auto timeout_cycles = timeout_us * clock_get_core_clock_ticks_per_us();
    do {
        uint8_t value = 0;
        read(address, &value, sizeof(value));
        if ((value & ESCREG_SMENABLE_BIT) == expected)
            return;
    } while (hpm_csr_get_core_cycle() - start < timeout_cycles);
    sync_manager_timed_out_ = true;
}

extern "C" {
void ESC_read(uint16_t address, void* buf, uint16_t len) { Esc::read(address, buf, len); }
void ESC_write(uint16_t address, void* buf, uint16_t len) {
    // SOES has no error return for PDI writes and can keep writing until it returns to Slave.
    if (!Esc::sync_manager_timed_out())
        Esc::write(address, buf, len);
}
// Esc::poll_startup initializes the hardware before SOES starts.
void ESC_init(const esc_cfg_t*) {}
}

} // namespace librmcs::firmware::ecat
