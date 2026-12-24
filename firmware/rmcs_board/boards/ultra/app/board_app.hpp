#pragma once

#include <cstdint>

#include <hpm_clock_drv.h>
#include <hpm_dmamux_src.h>
#include <hpm_gpiom_soc_drv.h>
#include <hpm_ioc_regs.h>
#include <hpm_iomux.h>
#include <hpm_soc.h>
#include <hpm_trgm_regs.h>
#include <hpm_trgmmux_src.h>

#include "firmware/rmcs_board/app/src/buzzer/pwmv2_buzzer.hpp"
#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/led/ws2812_pwmv2.hpp"
#if defined(LIBRMCS_ENABLE_ETHERCAT)
# include <librmcs/spec/rmcs_board_ultra/ethercat.hpp>

# include "firmware/rmcs_board/app/src/ecat/ethercat_hardware.hpp"
# include "firmware/rmcs_board/app/src/ecat/jl1111.hpp"
#endif

namespace librmcs::firmware::board {

// Logical CAN ports follow the connector positions, not the MCAN instance numbers.
#define BOARD_CAN0(prefix, suffix) prefix##2##suffix
#define BOARD_CAN1(prefix, suffix) prefix##1##suffix
#define BOARD_CAN2(prefix, suffix) prefix##3##suffix
#define BOARD_CAN3(prefix, suffix) prefix##0##suffix

#define BOARD_UART_DBUS(prefix, suffix) prefix##2##suffix
#define BOARD_UART0(prefix, suffix)     prefix##6##suffix
#define BOARD_UART1(prefix, suffix)     prefix##0##suffix
#define BOARD_UART2(prefix, suffix)     prefix##7##suffix

#define BOARD_RS4850(prefix, suffix) prefix##1##suffix
#define BOARD_RS4851(prefix, suffix) prefix##4##suffix

inline constexpr bool kRejectInvalidUartConfig = true;

#define BOARD_SPI_BMI088(prefix, suffix) prefix##3##suffix

inline constexpr GpioPin kBmi088GyroIntPin = make_gpio_pin<gpiom_soc_gpio0, 'D', 7, false>();
inline constexpr GpioPin kBmi088AccelIntPin = make_gpio_pin<gpiom_soc_gpio0, 'D', 6, false>();
inline constexpr GpioPin kBmi088GyroChipSelectPin =
    make_gpio_pin<gpiom_core0_fast, 'C', 19, false>();
inline constexpr GpioPin kBmi088AccelChipSelectPin =
    make_gpio_pin<gpiom_core0_fast, 'C', 21, false>();

void spi_bmi088_irq_handler();
void bmi088_gyro_dataready_irq_handler();
void bmi088_accel_dataready_irq_handler();

inline constexpr GpioPin kImuHeaterPin = make_gpio_pin<gpiom_soc_gpio0, 'C', 2>();
inline constexpr uintptr_t kImuHeaterTimerBase = HPM_GPTMR1_BASE;
inline constexpr clock_name_t kImuHeaterTimerClock = clock_gptmr1;
inline constexpr uint32_t kImuHeaterPwmFunction = IOC_PC02_FUNC_CTL_GPTMR1_COMP_1;
inline constexpr bool kImuHeaterPwmOnPioc = false;
inline constexpr uint8_t kImuHeaterTimerChannel = 1;

inline constexpr auto kModeSwitchPin = make_gpio_pin<gpiom_soc_gpio0, 'F', 17, false>();
#if defined(LIBRMCS_ENABLE_ETHERCAT)
using EthercatPhy = ecat::Jl1111;
using EthercatIdentity = librmcs::spec::rmcs_board_ultra::EthercatIdentity;
inline constexpr EthercatPhy::Config kEthercatPhyConfig{.port0_address = 0, .port1_address = 1};
inline constexpr uint32_t kEthercatReferenceClockSettleQuarterUs = 1'000 * 4;
inline constexpr uint32_t kEthercatPhyStartupQuarterUs = 15'000 * 4;
extern const ecat::EthercatHardware::Config kEthercatHardwareConfig;
#else
inline constexpr auto kUserHsFsSwitchPin = kModeSwitchPin;
#endif

inline constexpr buzzer::Pwmv2Buzzer::Config kBuzzerConfig{
    .output = {.base = HPM_PWM1_BASE, .clock = clock_pwm1, .channel = 7},
    .pin = make_gpio_pin<gpiom_soc_gpio0, 'F', 15>(),
    .pwm_function = IOC_PF15_FUNC_CTL_PWM1_P_7,
};

inline constexpr led::Ws2812Pwmv2::Config kWs2812Config{
    .output = {.base = HPM_PWM0_BASE, .clock = clock_pwm0, .channel = 5},
    .pin_pad = IOC_PAD_PE05,
    .pin_function = IOC_PE05_FUNC_CTL_PWM0_P_5,
    .trgm_base = HPM_TRGM0_BASE,
    .trgm_dma_output = TRGM_DMACFG_0,
    .trgm_dma_source = HPM_TRGM0_DMA_SRC_PWM0_2,
    .dmamux_source = HPM_DMA_SRC_MOT_0,
};

} // namespace librmcs::firmware::board
