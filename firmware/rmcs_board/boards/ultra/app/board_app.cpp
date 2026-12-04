#include "board_app.hpp"

#include <cstdint>
#include <initializer_list>

#include <hpm_clock_drv.h>
#include <hpm_common.h>
#include <hpm_gpio_drv.h>
#include <hpm_interrupt.h>
#include <hpm_ioc_regs.h>
#include <hpm_iomux.h>
#include <hpm_mcan_regs.h>
#include <hpm_soc.h>
#include <hpm_soc_ip_feature.h>
#include <hpm_soc_irq.h>
#include <hpm_spi_regs.h>
#include <hpm_uart_drv.h>
#include <hpm_uart_regs.h>

#include "core/src/utility/assert.hpp"
#include "firmware/rmcs_board/app/src/app.hpp"
#include "firmware/rmcs_board/app/src/can/can.hpp"
#include "firmware/rmcs_board/app/src/spi/spi.hpp"
#include "firmware/rmcs_board/app/src/uart/uart.hpp"
#include "firmware/rmcs_board/app/src/uart/uart_ports.hpp"

#if defined(LIBRMCS_ENABLE_ETHERCAT)
# include <hpm_gpiom_soc_drv.h>
# include <hpm_sysctl_drv.h>

# include "firmware/rmcs_board/app/src/ecat/ethercat_hardware.hpp"
# include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"

namespace librmcs::firmware::board {
namespace {

constexpr ecat::EthercatHardware::PinMux kEthercatPins[]{
    // PA09 is routed to ECAT0 RX_ER on the Ultra prototype wiring.
    {.pad = IOC_PAD_PA09,     .function = IOC_PA09_FUNC_CTL_GPIO_A_09},
    {.pad = IOC_PAD_PA30,     .function = IOC_PA30_FUNC_CTL_ESC0_MDIO},
    {.pad = IOC_PAD_PA31,      .function = IOC_PA31_FUNC_CTL_ESC0_MDC},
    {.pad = IOC_PAD_PE01,    .function = IOC_PE01_FUNC_CTL_ESC0_CTR_5},
    {.pad = IOC_PAD_PE04,    .function = IOC_PE04_FUNC_CTL_ESC0_CTR_2},

    {.pad = IOC_PAD_PA16,  .function = IOC_PA16_FUNC_CTL_ESC0_P0_RXDV},
    {.pad = IOC_PAD_PA17, .function = IOC_PA17_FUNC_CTL_ESC0_P0_RXD_0},
    {.pad = IOC_PAD_PA18, .function = IOC_PA18_FUNC_CTL_ESC0_P0_RXD_1},
    {.pad = IOC_PAD_PA19, .function = IOC_PA19_FUNC_CTL_ESC0_P0_RXD_2},
    {.pad = IOC_PAD_PA20, .function = IOC_PA20_FUNC_CTL_ESC0_P0_RXD_3},
    {.pad = IOC_PAD_PA21,  .function = IOC_PA21_FUNC_CTL_ESC0_P0_RXCK},
    {.pad = IOC_PAD_PA24,  .function = IOC_PA24_FUNC_CTL_ESC0_P0_TXCK},
    {.pad = IOC_PAD_PA25, .function = IOC_PA25_FUNC_CTL_ESC0_P0_TXD_0},
    {.pad = IOC_PAD_PA26, .function = IOC_PA26_FUNC_CTL_ESC0_P0_TXD_1},
    {.pad = IOC_PAD_PA27, .function = IOC_PA27_FUNC_CTL_ESC0_P0_TXD_2},
    {.pad = IOC_PAD_PA28, .function = IOC_PA28_FUNC_CTL_ESC0_P0_TXD_3},
    {.pad = IOC_PAD_PA29,  .function = IOC_PA29_FUNC_CTL_ESC0_P0_TXEN},

    {.pad = IOC_PAD_PF02,  .function = IOC_PF02_FUNC_CTL_ESC0_P1_TXCK},
    {.pad = IOC_PAD_PF03, .function = IOC_PF03_FUNC_CTL_ESC0_P1_TXD_0},
    {.pad = IOC_PAD_PF04, .function = IOC_PF04_FUNC_CTL_ESC0_P1_TXD_1},
    {.pad = IOC_PAD_PF05, .function = IOC_PF05_FUNC_CTL_ESC0_P1_TXD_2},
    {.pad = IOC_PAD_PF06, .function = IOC_PF06_FUNC_CTL_ESC0_P1_TXD_3},
    {.pad = IOC_PAD_PF07,  .function = IOC_PF07_FUNC_CTL_ESC0_P1_TXEN},
    {.pad = IOC_PAD_PF08,  .function = IOC_PF08_FUNC_CTL_ESC0_P1_RXDV},
    {.pad = IOC_PAD_PF09, .function = IOC_PF09_FUNC_CTL_ESC0_P1_RXD_0},
    {.pad = IOC_PAD_PF10, .function = IOC_PF10_FUNC_CTL_ESC0_P1_RXD_1},
    {.pad = IOC_PAD_PF11, .function = IOC_PF11_FUNC_CTL_ESC0_P1_RXD_2},
    {.pad = IOC_PAD_PF12, .function = IOC_PF12_FUNC_CTL_ESC0_P1_RXD_3},
    {.pad = IOC_PAD_PF13,  .function = IOC_PF13_FUNC_CTL_ESC0_P1_RXCK},
    {.pad = IOC_PAD_PF14,  .function = IOC_PF14_FUNC_CTL_ESC0_P1_RXER},
};

constexpr ecat::EthercatHardware::ReferenceClock kEthercatReferenceClock{
    .pin = {.pad = IOC_PAD_PA23, .function = IOC_PA23_FUNC_CTL_GPTMR2_COMP_0},
    .timer_base = HPM_GPTMR2_BASE,
    .channel = 0,
    .resource = sysctl_resource_gptmr2,
    .node = clock_node_gptmr2,
    .clock = clock_gptmr2,
};

} // namespace

constinit const ecat::EthercatHardware::Config kEthercatHardwareConfig{
    .pins = kEthercatPins,
    .reference_clock = kEthercatReferenceClock,
    .phy_reset = make_gpio_pin<gpiom_soc_gpio0, 'E', 0, false>(),
    // LED1 is strapped low, so its asserted level is high. The ESC expects nMII_LINK.
    .port0_link = {.control = 5, .invert = true},
    .port1_link = {.control = 2, .invert = true},
    .phy_address_offset = kEthercatPhyConfig.port0_address,
};

} // namespace librmcs::firmware::board
#endif

namespace librmcs::firmware {

void App::init_user_button_and_switch_pins() {
    board::kModeSwitchPin.configure_controller();
    board::kModeSwitchPin.configure_as_input();
    board::kModeSwitchPin.configure_ioc_function();
    board::kModeSwitchPin.configure_pad_control(IOC_PAD_PAD_CTL_HYS_SET(1));
}

} // namespace librmcs::firmware

namespace librmcs::firmware::can {

void Can::init_pins(MCAN_Type* ptr) {
    if (ptr == HPM_MCAN0) {
        HPM_IOC->PAD[IOC_PAD_PD01].FUNC_CTL = IOC_PD01_FUNC_CTL_MCAN0_RXD;
        HPM_IOC->PAD[IOC_PAD_PD00].FUNC_CTL = IOC_PD00_FUNC_CTL_MCAN0_TXD;
    } else if (ptr == HPM_MCAN1) {
        HPM_IOC->PAD[IOC_PAD_PD04].FUNC_CTL = IOC_PD04_FUNC_CTL_MCAN1_RXD;
        HPM_IOC->PAD[IOC_PAD_PD05].FUNC_CTL = IOC_PD05_FUNC_CTL_MCAN1_TXD;
    } else if (ptr == HPM_MCAN2) {
        HPM_IOC->PAD[IOC_PAD_PD09].FUNC_CTL = IOC_PD09_FUNC_CTL_MCAN2_RXD;
        HPM_IOC->PAD[IOC_PAD_PD08].FUNC_CTL = IOC_PD08_FUNC_CTL_MCAN2_TXD;
    } else if (ptr == HPM_MCAN3) {
        HPM_IOC->PAD[IOC_PAD_PC14].FUNC_CTL = IOC_PC14_FUNC_CTL_MCAN3_RXD;
        HPM_IOC->PAD[IOC_PAD_PC15].FUNC_CTL = IOC_PC15_FUNC_CTL_MCAN3_TXD;
    }
}

} // namespace librmcs::firmware::can

namespace librmcs::firmware::spi {

uint32_t Spi::init_hardware(SPI_Type* ptr) {
    core::utility::assert_always(ptr == HPM_SPI3);
    clock_add_to_group(clock_spi3, 0);
    core::utility::assert_always(
        clock_set_source_divider(clock_spi3, clk_src_pll1_clk0, 5) == status_success);

    for (const auto* pin : {&board::kBmi088GyroChipSelectPin, &board::kBmi088AccelChipSelectPin}) {
        pin->configure_controller();
        pin->configure_ioc_function();
        pin->set_active(false);
        pin->configure_as_output();
    }

    HPM_IOC->PAD[IOC_PAD_PC20].FUNC_CTL =
        IOC_PC20_FUNC_CTL_SPI3_SCLK | IOC_PAD_FUNC_CTL_LOOP_BACK_MASK;
    HPM_IOC->PAD[IOC_PAD_PC22].FUNC_CTL = IOC_PC22_FUNC_CTL_SPI3_MISO;
    HPM_IOC->PAD[IOC_PAD_PC23].FUNC_CTL = IOC_PC23_FUNC_CTL_SPI3_MOSI;

    for (const auto* pin : {&board::kBmi088GyroIntPin, &board::kBmi088AccelIntPin}) {
        pin->configure_controller();
        pin->configure_ioc_function();
        pin->configure_as_input();
        pin->configure_interrupt(gpio_interrupt_trigger_edge_falling);
        pin->clear_interrupt_flag();
        pin->enable_interrupt();
    }
    intc_m_enable_irq_with_priority(IRQn_GPIO0_D, 1);

    return clock_get_frequency(clock_spi3);
}

} // namespace librmcs::firmware::spi

namespace librmcs::firmware::uart {

uint32_t Uart::init_hardware(UART_Type* ptr) {
    constexpr uint32_t tx_pad = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(1);
    constexpr uint32_t rx_pad = tx_pad | IOC_PAD_PAD_CTL_HYS_SET(1);
    clock_name_t clock;
    uint32_t de_pad = 0;
    uint32_t de_function = 0;
    if (ptr == HPM_UART6) {
        clock = clock_uart6;
        HPM_IOC->PAD[IOC_PAD_PC24].PAD_CTL = tx_pad;
        HPM_IOC->PAD[IOC_PAD_PC24].FUNC_CTL = IOC_PC24_FUNC_CTL_UART6_TXD;
        HPM_IOC->PAD[IOC_PAD_PC25].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PC25].FUNC_CTL = IOC_PC25_FUNC_CTL_UART6_RXD;
    } else if (ptr == HPM_UART0) {
        clock = clock_uart0;
        HPM_IOC->PAD[IOC_PAD_PA00].PAD_CTL = tx_pad;
        HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
        HPM_IOC->PAD[IOC_PAD_PA01].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
    } else if (ptr == HPM_UART7) {
        clock = clock_uart7;
        HPM_IOC->PAD[IOC_PAD_PC31].PAD_CTL = tx_pad;
        HPM_IOC->PAD[IOC_PAD_PC31].FUNC_CTL = IOC_PC31_FUNC_CTL_UART7_TXD;
        HPM_IOC->PAD[IOC_PAD_PC30].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PC30].FUNC_CTL = IOC_PC30_FUNC_CTL_UART7_RXD;
    } else if (ptr == HPM_UART1) {
        clock = clock_uart1;
        de_pad = IOC_PAD_PC05;
        de_function = IOC_PC05_FUNC_CTL_UART1_DE;
        HPM_IOC->PAD[IOC_PAD_PC06].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PC06].FUNC_CTL = IOC_PC06_FUNC_CTL_UART1_RXD;
        HPM_IOC->PAD[IOC_PAD_PC07].PAD_CTL = tx_pad;
        HPM_IOC->PAD[IOC_PAD_PC07].FUNC_CTL = IOC_PC07_FUNC_CTL_UART1_TXD;
    } else if (ptr == HPM_UART4) {
        clock = clock_uart4;
        de_pad = IOC_PAD_PC18;
        de_function = IOC_PC18_FUNC_CTL_UART4_DE;
        HPM_IOC->PAD[IOC_PAD_PC17].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PC17].FUNC_CTL = IOC_PC17_FUNC_CTL_UART4_RXD;
        HPM_IOC->PAD[IOC_PAD_PC16].PAD_CTL = tx_pad;
        HPM_IOC->PAD[IOC_PAD_PC16].FUNC_CTL = IOC_PC16_FUNC_CTL_UART4_TXD;
    } else {
        core::utility::assert_always(ptr == HPM_UART2);
        clock = clock_uart2;
        HPM_IOC->PAD[IOC_PAD_PC09].PAD_CTL = rx_pad;
        HPM_IOC->PAD[IOC_PAD_PC09].FUNC_CTL = IOC_PC09_FUNC_CTL_UART2_RXD;
    }

    clock_add_to_group(clock, 0);
    core::utility::assert_always(
        clock_set_source_divider(clock, clk_src_osc24m, 1) == status_success);
    if (de_pad != 0) {
        // RE# and DE are tied: low receives, high transmits. Let UART own the
        // turnaround, including the last stop bit; DMA completion is too early.
        static_assert(HPM_IP_FEATURE_UART_DE_DELAY == 1);
        constexpr uint8_t de_delay_divided_clock_ticks = 2;
        uart_set_de_delay_before_start_bit(ptr, de_delay_divided_clock_ticks);
        uart_set_de_delay_after_stop_bit(ptr, de_delay_divided_clock_ticks);
        HPM_IOC->PAD[de_pad].PAD_CTL = IOC_PAD_PAD_CTL_PE_SET(1);
        HPM_IOC->PAD[de_pad].FUNC_CTL = de_function;
    }
    return clock_get_frequency(clock);
}

} // namespace librmcs::firmware::uart

namespace librmcs::firmware::board {

SDK_DECLARE_EXT_ISR_M(IRQn_GPIO0_D, bmi088_dataready_isr)
void bmi088_dataready_isr() {
    if (kBmi088GyroIntPin.check_clear_interrupt_flag())
        bmi088_gyro_dataready_irq_handler();
    if (kBmi088AccelIntPin.check_clear_interrupt_flag())
        bmi088_accel_dataready_irq_handler();
}

SDK_DECLARE_EXT_ISR_M(BOARD_SPI_BMI088(IRQn_SPI, ), spi_bmi088_isr)
void spi_bmi088_isr() { spi_bmi088_irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_UART0(IRQn_UART, ), uart0_isr)
void uart0_isr() { uart_array[0]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_UART1(IRQn_UART, ), uart1_isr)
void uart1_isr() { uart_array[1]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_UART2(IRQn_UART, ), uart2_isr)
void uart2_isr() { uart_array[2]->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_UART_DBUS(IRQn_UART, ), uart_dbus_isr)
void uart_dbus_isr() { uart_dbus->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_RS4850(IRQn_UART, ), rs4850_isr)
void rs4850_isr() { rs4850->irq_handler(); }

SDK_DECLARE_EXT_ISR_M(BOARD_RS4851(IRQn_UART, ), rs4851_isr)
void rs4851_isr() { rs4851->irq_handler(); }

} // namespace librmcs::firmware::board
