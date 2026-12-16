#include "firmware/rmcs_board/app/src/ecat/slave.hpp"

#include <cstdint>
#include <span>

extern "C" {
#include <ecat_slv.h>
#include <esc.h>
}

#include "core/src/protocol/ethercat/process_data.hpp"
#include "core/src/utility/assert.hpp"
#include "firmware/rmcs_board/app/src/ecat/esc.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"
#include "firmware/rmcs_board/app/src/utility/interrupt_safe_buffer.hpp"

namespace librmcs::firmware::ecat {

using core::protocol::ethercat::ProcessData;

extern "C" {
extern uint8_t rxpdo[ProcessData::kSize];
extern uint8_t txpdo[ProcessData::kSize];
}

bool Slave::try_start() {
    if (!esc_.poll_startup())
        return false;

    esc_cfg_t config{};
    config.esc_hw_eep_handler = Esc::service_eeprom;
    config.safeoutput_override = [] { slave->reset_session(); };
    ecat_slv_init(&config);
    if (stop_on_sync_manager_timeout())
        return false;
    esc_.enable_links();
    return true;
}

void Slave::poll() {
    if (!ready_) {
        ready_ = try_start();
        return;
    }

    const auto previous_state = ESCvar.ALstatus;
    ecat_slv_poll();
    const bool operational = !Esc::sync_manager_timed_out() && ESCvar.ALstatus == ESCop;
    const auto now = timer::Timer::timestamp_quarter_us();
    if (operational && !was_operational_)
        last_outputs_quarter_us_ = now;

    // SOES' optional software watchdog counts iterations, not time.
    constexpr uint32_t pd_timeout_quarter_us = 100'000 * 4;
    if (operational && now - last_outputs_quarter_us_ >= pd_timeout_quarter_us)
        ESC_ALstatusgotoerror(ESCsafeop | ESCerror, ALERR_WATCHDOG);
    if (stop_on_sync_manager_timeout())
        return;
    was_operational_ = ESCvar.ALstatus == ESCop;

    const bool new_outputs = (ESCvar.ALevent & ESCREG_ALEVENT_SM2) != 0;
    if (session_.expire())
        reset_session();
    DIG_process(DIG_PROCESS_OUTPUTS_FLAG);
    if (new_outputs || ESCvar.ALstatus != previous_state)
        DIG_process(DIG_PROCESS_INPUTS_FLAG);
}

bool Slave::stop_on_sync_manager_timeout() {
    if (!esc_.stop_on_sync_manager_timeout())
        return false;

    reset_session();
    ready_ = false;
    return true;
}

void Slave::receive_process_data() {
    if (ESCvar.ALstatus != ESCop)
        return;

    const uint32_t sm2_rx_qus = timer::Timer::timestamp_quarter_us();
    last_outputs_quarter_us_ = sm2_rx_qus;
    const auto frame = ProcessData::decode(std::as_bytes(std::span{rxpdo}));
    if (!frame)
        return;

    if (process_data_.epoch() == 0) {
        if (frame->epoch == retired_epoch_ || frame->sequence > 1 || frame->acknowledgement != 0)
            return;
        process_data_.reset(frame->epoch);
    }

    const auto payload = process_data_.receive(*frame);
    if (payload && !payload->empty()) {
        active_rx_seq_ = frame->sequence;
        session_.feed(*payload, true);
        active_rx_seq_ = 0;
    }
#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
    diag_rx_seq_ = frame->sequence;
    diag_sm2_rx_qus_ = sm2_rx_qus;
    diag_sm2_done_qus_ = timer::Timer::timestamp_quarter_us();
    pending_diag_cycle_ = true;
#endif
}

void Slave::transmit_process_data() {
    if (session_.established() && !process_data_.busy()) {
        if (const auto* batch = transmit_buffer_.pop_batch()) {
            core::utility::assert_always(process_data_.enqueue(batch->data()));
            utility::InterruptSafeBuffer::release_batch(batch);
        }
    }
    const uint32_t sm3_load_qus = timer::Timer::timestamp_quarter_us();
    const uint32_t tx_seq = process_data_.write(std::as_writable_bytes(std::span{txpdo}));
#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
    if (session_.established() && pending_diag_cycle_) {
        pending_diag_cycle_ = false;
        static_cast<void>(serializer_.write_latency_diag({
            .kind = data::LatencyDiagKind::kEcatCycle,
            .bus = 0,
            .can_id = 0,
            .board_qus = diag_sm2_rx_qus_,
            .aux0 = diag_rx_seq_,
            .aux1 = tx_seq,
            .aux2 = diag_sm2_done_qus_,
            .aux3 = sm3_load_qus,
        }));
    }
#else
    (void)sm3_load_qus;
    (void)tx_seq;
#endif
}

void Slave::reset_session() {
    if (process_data_.epoch() != 0)
        retired_epoch_ = process_data_.epoch();
    process_data_.reset(0);
    active_rx_seq_ = 0;
    pending_diag_cycle_ = false;
    session_.deactivate();
    session_.finish_transfer();
    transmit_buffer_.clear();
}

extern "C" {
void cb_set_outputs() { slave->receive_process_data(); }
void cb_get_inputs() { slave->transmit_process_data(); }
}

} // namespace librmcs::firmware::ecat
