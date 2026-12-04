#pragma once

#include <hpm_dmamux_src.h>
#include <hpm_soc.h>
#include <hpm_soc_irq.h>
#include <hpm_uart_drv.h>

#include <librmcs/data/datas.hpp>

#include "firmware/rmcs_board/app/src/uart/uart.hpp"

namespace librmcs::firmware::rs485 {

#define BOARD_RS4850_IRQ IRQn_UART1
#define BOARD_RS4851_IRQ IRQn_UART4

inline constexpr uart::HardwareConfig kConfigs[]{
    {.base = HPM_UART1_BASE,
     .irq_num = BOARD_RS4850_IRQ,
     .dma_src_tx = HPM_DMA_SRC_UART1_TX,
     .dma_src_rx = HPM_DMA_SRC_UART1_RX},
    {.base = HPM_UART4_BASE,
     .irq_num = BOARD_RS4851_IRQ,
     .dma_src_tx = HPM_DMA_SRC_UART4_TX,
     .dma_src_rx = HPM_DMA_SRC_UART4_RX},
};

inline constinit uart::Uart::Lazy ports[]{
    uart::Uart::Lazy{data::DataId::kRs4850, kConfigs[0], 115200, parity_none},
    uart::Uart::Lazy{data::DataId::kRs4851, kConfigs[1], 115200, parity_none},
};

} // namespace librmcs::firmware::rs485
