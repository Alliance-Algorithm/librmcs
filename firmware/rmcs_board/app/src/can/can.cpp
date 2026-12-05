#include "firmware/rmcs_board/app/src/can/can.hpp"

#include <hpm_interrupt.h>

#include <librmcs/data/datas.hpp>

#include "board_app.hpp"
#include "firmware/rmcs_board/app/src/peripherals.hpp"

namespace librmcs::firmware::board {

SDK_DECLARE_EXT_ISR_M(BOARD_CAN0(IRQn_MCAN, ), can0_isr)
void can0_isr() { can::can_array[0]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_CAN1(IRQn_MCAN, ), can1_isr)
void can1_isr() { can::can_array[1]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_CAN2(IRQn_MCAN, ), can2_isr)
void can2_isr() { can::can_array[2]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_CAN3(IRQn_MCAN, ), can3_isr)
void can3_isr() { can::can_array[3]->irq_handler(); }

} // namespace librmcs::firmware::board

namespace librmcs::firmware {

bool Peripherals::write_can(data::DataId id, const data::CanDataView& data) {
    switch (id) {
    case data::DataId::kCan0: can::can_array[0]->handle_downlink(data); return true;
    case data::DataId::kCan1: can::can_array[1]->handle_downlink(data); return true;
    case data::DataId::kCan2: can::can_array[2]->handle_downlink(data); return true;
    case data::DataId::kCan3: can::can_array[3]->handle_downlink(data); return true;
    default: return false;
    }
}

} // namespace librmcs::firmware
