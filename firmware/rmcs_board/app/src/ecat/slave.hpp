#pragma once

#include <cstdint>

#include "core/src/protocol/ethercat/process_data_channel.hpp"
#include "core/src/protocol/serializer.hpp"
#include "core/src/utility/immovable.hpp"
#include "firmware/rmcs_board/app/src/ecat/esc.hpp"
#include "firmware/rmcs_board/app/src/session.hpp"
#include "firmware/rmcs_board/app/src/utility/interrupt_safe_buffer.hpp"
#include "firmware/rmcs_board/app/src/utility/lazy.hpp"

namespace librmcs::firmware::ecat {

class Slave : private core::utility::Immovable {
public:
    void poll();
    core::protocol::Serializer& serializer() { return serializer_; }
    bool session_established() const { return session_.established(); }
    uint32_t active_rx_seq() const { return active_rx_seq_; }

    void receive_process_data();
    void transmit_process_data();

private:
    bool try_start();
    bool stop_on_sync_manager_timeout();
    void reset_session();

    Esc esc_;
    core::protocol::ethercat::ProcessDataChannel<2> process_data_;
    utility::InterruptSafeBuffer transmit_buffer_;
    core::protocol::Serializer serializer_{transmit_buffer_};
    Session session_{
        serializer_, [](void* context) { static_cast<Slave*>(context)->transmit_buffer_.clear(); },
        this};
    uint32_t last_outputs_quarter_us_ = 0;
    uint32_t retired_epoch_ = 0;
    uint32_t active_rx_seq_ = 0;
    uint32_t diag_rx_seq_ = 0;
    uint32_t diag_sm2_rx_qus_ = 0;
    uint32_t diag_sm2_done_qus_ = 0;
    bool pending_diag_cycle_ = false;
    bool ready_ = false;
    bool was_operational_ = false;
};

inline constinit utility::Lazy<Slave> slave;

} // namespace librmcs::firmware::ecat
