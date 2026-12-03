#include "firmware/rmcs_board/app/src/ecat/esc.hpp"

#include <cstddef>
#include <cstdint>

#include <hpm_esc_drv.h>
#include <hpm_esc_regs.h>
#include <hpm_soc.h>

extern "C" {
#include <esc.h>
}

#include "ethercat_phy.hpp"
#include "firmware/rmcs_board/app/src/ecat/sii.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"

namespace librmcs::firmware::ecat {

bool Esc::poll_startup() {
    using board::EthercatPhy;
    using timer::Timer;
    constexpr uint32_t eeprom_timeout_quarter_us = 20'000 * 4;
    constexpr uint32_t reference_clock_wait_quarter_us = 1'000 * 4;
    constexpr uint32_t phy_reset_wait_quarter_us = 15'000 * 4;
    const auto elapsed = Timer::timestamp_quarter_us() - phase_start_;
    switch (startup_) {
    case Startup::kClock:
        switch (phy_.poll_clocks()) {
        case EthercatPhy::ClockStartup::kPending: break;
        case EthercatPhy::ClockStartup::kReady:
            startup_ = Startup::kEeprom;
            phase_start_ = Timer::timestamp_quarter_us();
            break;
        case EthercatPhy::ClockStartup::kFailed: startup_ = Startup::kFailed; break;
        }
        break;
    case Startup::kEeprom:
        service_eeprom();
        if ((HPM_ESC->ESC_DL_STAT & ESC_ESC_DL_STAT_EPLC_MASK) != 0) {
            EthercatPhy::disconnect_links();
            startup_ = Startup::kReferenceClock;
            phase_start_ = Timer::timestamp_quarter_us();
        } else if (elapsed >= eeprom_timeout_quarter_us) {
            startup_ = Startup::kFailed;
        }
        break;
    case Startup::kReferenceClock:
        if (elapsed >= reference_clock_wait_quarter_us) {
            EthercatPhy::release_reset();
            startup_ = Startup::kPhyReset;
            phase_start_ = Timer::timestamp_quarter_us();
        }
        break;
    case Startup::kPhyReset:
        if (elapsed >= phy_reset_wait_quarter_us)
            startup_ = EthercatPhy::configure_links() ? Startup::kReady : Startup::kFailed;
        break;
    case Startup::kReady:
    case Startup::kFailed: break;
    }
    return startup_ == Startup::kReady;
}

void Esc::service_eeprom() {
    constexpr auto image = Sii::make_image();
    if ((HPM_ESC->EEPROM_CTRL_STAT & ESC_EEPROM_CTRL_STAT_BUSY_MASK) == 0)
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
}

extern "C" {
void ESC_read(uint16_t address, void* buf, uint16_t len) { Esc::read(address, buf, len); }
void ESC_write(uint16_t address, void* buf, uint16_t len) { Esc::write(address, buf, len); }
// Esc::poll_startup initializes the hardware before SOES starts.
void ESC_init(const esc_cfg_t*) {}
}

} // namespace librmcs::firmware::ecat
