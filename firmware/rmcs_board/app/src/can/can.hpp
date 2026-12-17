#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <hpm_clock_drv.h>
#include <hpm_common.h>
#include <hpm_mcan_drv.h>
#include <hpm_mcan_regs.h>
#include <hpm_mcan_soc.h>
#include <hpm_soc.h>
#include <hpm_soc_feature.h>

#include "board_app.hpp"
#include "core/include/librmcs/data/datas.hpp"
#include "core/src/protocol/protocol.hpp"
#include "core/src/protocol/serializer.hpp"
#include "core/src/utility/assert.hpp"
#include "core/src/utility/immovable.hpp"
#include "firmware/rmcs_board/app/src/buzzer/status_buzzer.hpp"
#include "firmware/rmcs_board/app/src/led/led.hpp"
#include "firmware/rmcs_board/app/src/peripherals.hpp"
#include "firmware/rmcs_board/app/src/timer/timer.hpp"
#include "firmware/rmcs_board/app/src/utility/lazy.hpp"

namespace librmcs::firmware::can {

struct HardwareConfig {
    uint32_t base;
    uint32_t irq_num;
    clock_name_t clock;
};

class Can : private core::utility::Immovable {
public:
    using Lazy = utility::Lazy<Can, data::DataId, HardwareConfig, uint32_t (*const)[], uint32_t>;

    explicit Can(
        data::DataId data_id, HardwareConfig board_config, uint32_t (*const ram_base)[],
        uint32_t ram_size)
        : data_id_(data_id)
        , can_base_(reinterpret_cast<MCAN_Type*>(board_config.base)) {

        const mcan_msg_buf_attr_t attr = {
            .ram_base = reinterpret_cast<uintptr_t>(ram_base),
            .ram_size = ram_size,
        };
        core::utility::assert_always(mcan_set_msg_buf_attr(can_base_, &attr) == status_success);

        init_pins(can_base_);
        clock_add_to_group(board_config.clock, 0);
        core::utility::assert_always(
            clock_set_source_divider(board_config.clock, clk_src_pll1_clk0, 10) == status_success);
        const uint32_t can_source_clock_freq = clock_get_frequency(board_config.clock);

        mcan_config_t config;
        mcan_get_default_config(can_base_, &config);
        config.baudrate = 1'000'000; // 1Mbps
        config.mode = mcan_mode_normal;
        config.enable_canfd = false;
        config.ram_config.txbuf_dedicated_txbuf_elem_count = 0;
        config.ram_config.txbuf_fifo_or_queue_elem_count = MCAN_TXBUF_SIZE_CAN_DEFAULT;
        config.ram_config.txfifo_or_txqueue_mode = MCAN_TXBUF_OPERATION_MODE_FIFO;
        config.disable_auto_retransmission = true;

        core::utility::assert_always(
            mcan_init(can_base_, &config, can_source_clock_freq) == status_success);
        mcan_enable_interrupts(
            can_base_, MCAN_INT_RXFIFO0_NEW_MSG | MCAN_INT_TX_EVT_FIFO_NEW_ENTRY);
        intc_m_enable_irq_with_priority(board_config.irq_num, 1);
    }

    void handle_downlink(const data::CanDataView& data) {
        mcan_tx_frame_t frame{};
        if (data.is_extended_can_id) {
            frame.use_ext_id = true;
            frame.ext_id = data.can_id;
        } else {
            frame.use_ext_id = false;
            frame.std_id = data.can_id;
        }
        frame.canfd_frame = false;
        frame.rtr = data.is_remote_transmission;

        uint8_t marker = 0;
#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
        if (Peripherals::latency_diag_enabled() && !data.is_extended_can_id) {
            marker = tx_marker_++;
            frame.event_fifo_control = 1;
            frame.message_marker_l = marker;
        }
#endif

        core::utility::assert_debug(data.can_data.size() <= 8);
        frame.dlc = data.can_data.size();
        if (!data.can_data.empty())
            std::memcpy(frame.data_8, data.can_data.data(), data.can_data.size());

        const uint32_t tx_qus = timer::Timer::timestamp_quarter_us();
        const hpm_stat_t status = mcan_transmit_via_txfifo_nonblocking(can_base_, &frame, nullptr);
        if (status != status_success) {
            led::led->downlink_buffer_full();
            buzzer::StatusBuzzer::downlink_buffer_full();
        }
#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
        else if (Peripherals::latency_diag_enabled() && !data.is_extended_can_id) {
            uint32_t lo = 0;
            uint32_t hi = 0;
            pack_can_words(data.can_data, lo, hi);
            static_cast<void>(Peripherals::uplink_serializer().write_latency_diag({
                .kind = data::LatencyDiagKind::kCanTx,
                .bus = bus_index(data_id_),
                .can_id = static_cast<uint16_t>(data.can_id),
                .board_qus = tx_qus,
                .aux0 = Peripherals::active_ecat_rx_seq(),
                .aux1 = lo,
                .aux2 = hi,
                .aux3 = (static_cast<uint32_t>(marker) << 8)
                      | static_cast<uint32_t>(data.can_data.size()),
            }));
        }
#else
        (void)marker;
        (void)tx_qus;
#endif
    }

    void handle_uplink(core::protocol::FieldId field_id, core::protocol::Serializer& serializer) {
        while (true) {
            mcan_rx_message_t rx;
            const hpm_stat_t status = mcan_read_rxfifo(can_base_, 0, &rx);
            if (status == status_mcan_rxfifo_empty)
                return;
            core::utility::assert_always(status == status_success);
            const uint32_t rx_qus = timer::Timer::timestamp_quarter_us();

            data::CanDataView data;
            // Classic CAN DLC values 8-15 all carry eight bytes; RTR carries none.
            const size_t data_length = rx.rtr ? 0U : std::min<size_t>(rx.dlc, 8);
            data.is_fdcan = false;
            data.is_extended_can_id = rx.use_ext_id;
            data.is_remote_transmission = rx.rtr;
            data.can_id = data.is_extended_can_id ? rx.ext_id : rx.std_id;
            data.can_data = {reinterpret_cast<const std::byte*>(rx.data_8), data_length};

            core::utility::assert_always(
                serializer.write_can(field_id, data)
                != core::protocol::Serializer::SerializeResult::kInvalidArgument);
#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
            if (Peripherals::latency_diag_enabled() && !data.is_extended_can_id) {
                uint32_t lo = 0;
                uint32_t hi = 0;
                pack_can_words(data.can_data, lo, hi);
                static_cast<void>(serializer.write_latency_diag({
                    .kind = data::LatencyDiagKind::kCanRx,
                    .bus = bus_index(field_id),
                    .can_id = static_cast<uint16_t>(data.can_id),
                    .board_qus = rx_qus,
                    .aux0 = lo,
                    .aux1 = hi,
                    .aux2 = static_cast<uint32_t>(data_length),
                    .aux3 = 0,
                }));
            }
#else
            (void)rx_qus;
#endif
        }
    }

    void handle_tx_evt_fifo() {
        while (true) {
            mcan_tx_event_fifo_elem_t tx_evt{};
            const hpm_stat_t status = mcan_read_tx_evt_fifo(can_base_, &tx_evt);
            if (status == status_mcan_tx_evt_fifo_empty)
                return;
            core::utility::assert_always(status == status_success);
            const uint32_t tx_done_qus = timer::Timer::timestamp_quarter_us();

#if defined(LIBRMCS_ENABLE_LATENCY_DIAG) && LIBRMCS_ENABLE_LATENCY_DIAG
            if (Peripherals::latency_diag_enabled() && !tx_evt.extend_id) {
                static_cast<void>(Peripherals::uplink_serializer().write_latency_diag({
                    .kind = data::LatencyDiagKind::kCanTxDone,
                    .bus = bus_index(data_id_),
                    .can_id = static_cast<uint16_t>(tx_evt.std_id),
                    .board_qus = tx_done_qus,
                    .aux0 = static_cast<uint32_t>(tx_evt.message_marker),
                    .aux1 = static_cast<uint32_t>(tx_evt.tx_timestamp),
                    .aux2 = static_cast<uint32_t>(tx_evt.event_type),
                    .aux3 = static_cast<uint32_t>(tx_evt.dlc),
                }));
            }
#else
            (void)tx_done_qus;
#endif
        }
    }

    void irq_handler() {
        const uint32_t flags = mcan_get_interrupt_flags(can_base_);

        if (!flags) [[unlikely]]
            return;

        uint32_t remaining_flags = flags;
        if (flags & MCAN_INT_RXFIFO0_NEW_MSG) [[likely]] {
            mcan_clear_interrupt_flags(can_base_, MCAN_INT_RXFIFO0_NEW_MSG);

            auto& serializer = Peripherals::uplink_serializer();
            handle_uplink(data_id_, serializer);

            remaining_flags &= ~MCAN_INT_RXFIFO0_NEW_MSG;
        }

        if (flags & MCAN_INT_TX_EVT_FIFO_NEW_ENTRY) {
            mcan_clear_interrupt_flags(can_base_, MCAN_INT_TX_EVT_FIFO_NEW_ENTRY);
            handle_tx_evt_fifo();
            remaining_flags &= ~MCAN_INT_TX_EVT_FIFO_NEW_ENTRY;
        }

        if (remaining_flags != 0U)
            mcan_clear_interrupt_flags(can_base_, remaining_flags);
    }

private:
    static uint8_t bus_index(data::DataId id) noexcept {
        switch (id) {
        case data::DataId::kCan0: return 0;
        case data::DataId::kCan1: return 1;
        case data::DataId::kCan2: return 2;
        case data::DataId::kCan3: return 3;
        default: return 0xFF;
        }
    }

    static void pack_can_words(std::span<const std::byte> data, uint32_t& lo, uint32_t& hi) noexcept {
        uint8_t buf[8]{};
        const size_t n = std::min<size_t>(data.size(), 8);
        if (n > 0)
            std::memcpy(buf, data.data(), n);
        std::memcpy(&lo, buf, 4);
        std::memcpy(&hi, buf + 4, 4);
    }

    static void init_pins(MCAN_Type* ptr);

    const data::DataId data_id_;
    MCAN_Type* can_base_;
    uint8_t tx_marker_{0};
};

ATTR_PLACE_AT(".ahb_sram")
inline constinit uint32_t can_msg_buffer[4][MCAN_MSG_BUF_SIZE_IN_WORDS]{};
static_assert(MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1);

constexpr HardwareConfig kBoardConfigs[] = {
    {.base = BOARD_CAN0(HPM_MCAN, _BASE),
     .irq_num = BOARD_CAN0(IRQn_MCAN, ),
     .clock = BOARD_CAN0(clock_can, )},
    {.base = BOARD_CAN1(HPM_MCAN, _BASE),
     .irq_num = BOARD_CAN1(IRQn_MCAN, ),
     .clock = BOARD_CAN1(clock_can, )},
    {.base = BOARD_CAN2(HPM_MCAN, _BASE),
     .irq_num = BOARD_CAN2(IRQn_MCAN, ),
     .clock = BOARD_CAN2(clock_can, )},
    {.base = BOARD_CAN3(HPM_MCAN, _BASE),
     .irq_num = BOARD_CAN3(IRQn_MCAN, ),
     .clock = BOARD_CAN3(clock_can, )},
};

inline constinit Can::Lazy can_array[]{
    Can::Lazy{data::DataId::kCan0, kBoardConfigs[0], &can_msg_buffer[0], sizeof(can_msg_buffer[0])},
    Can::Lazy{data::DataId::kCan1, kBoardConfigs[1], &can_msg_buffer[1], sizeof(can_msg_buffer[1])},
    Can::Lazy{data::DataId::kCan2, kBoardConfigs[2], &can_msg_buffer[2], sizeof(can_msg_buffer[2])},
    Can::Lazy{data::DataId::kCan3, kBoardConfigs[3], &can_msg_buffer[3], sizeof(can_msg_buffer[3])},
};

} // namespace librmcs::firmware::can
