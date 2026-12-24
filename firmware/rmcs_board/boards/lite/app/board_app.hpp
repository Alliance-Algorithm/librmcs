#pragma once

#include <cstdint>
#include <iterator>

#include <hpm_clock_drv.h>
#include <hpm_gpiom_soc_drv.h>
#include <hpm_iomux.h>
#include <hpm_soc.h>

#include "core/include/librmcs/spec/rmcs_board_lite/gpio.hpp" // IWYU pragma: export
#include "firmware/rmcs_board/app/src/gpio/analog_gpio_pin.hpp"
#include "firmware/rmcs_board/app/src/gpio/gpio_pin.hpp"

namespace librmcs::firmware::board {

namespace spec = librmcs::spec::rmcs_board_lite; // NOLINT(misc-unused-alias-decls)

#define BOARD_CAN0(prefix, suffix) prefix##1##suffix
#define BOARD_CAN1(prefix, suffix) prefix##0##suffix
#define BOARD_CAN2(prefix, suffix) prefix##3##suffix
#define BOARD_CAN3(prefix, suffix) prefix##2##suffix

#define BOARD_UART_DBUS(prefix, suffix) prefix##7##suffix
#define BOARD_UART0(prefix, suffix)     prefix##0##suffix
#define BOARD_UART1(prefix, suffix)     prefix##2##suffix

inline constexpr bool kRejectInvalidUartConfig = false;

#define BOARD_SPI_BMI088(prefix, suffix) prefix##1##suffix

constexpr GpioPin kBmi088GyroIntPin = make_gpio_pin<gpiom_soc_gpio0, 'B', 12, false>();
constexpr GpioPin kBmi088AccelIntPin = make_gpio_pin<gpiom_soc_gpio0, 'B', 10, false>();
constexpr GpioPin kBmi088GyroChipSelectPin = make_gpio_pin<gpiom_core0_fast, 'B', 11, false>();
constexpr GpioPin kBmi088AccelChipSelectPin = make_gpio_pin<gpiom_core0_fast, 'B', 13, false>();

void spi_bmi088_irq_handler();

void bmi088_gyro_dataready_irq_handler();
void bmi088_accel_dataready_irq_handler();

inline constexpr GpioPin kImuHeaterPin = make_gpio_pin<gpiom_soc_gpio0, 'A', 26>();
inline constexpr uintptr_t kImuHeaterTimerBase = HPM_GPTMR2_BASE;
inline constexpr clock_name_t kImuHeaterTimerClock = clock_gptmr2;
inline constexpr uint32_t kImuHeaterPwmFunction = IOC_PA26_FUNC_CTL_GPTMR2_COMP_2;
inline constexpr bool kImuHeaterPwmOnPioc = false;
inline constexpr uint8_t kImuHeaterTimerChannel = 2;

constexpr GpioPin kUserButtonPin = make_gpio_pin<gpiom_soc_gpio0, 'A', 7, false>();
constexpr GpioPin kUserHsFsSwitchPin = make_gpio_pin<gpiom_soc_gpio0, 'A', 31, false>();

constexpr AnalogGpioPin kWs2812Pin = {
    make_gpio_pin<gpiom_soc_gpio0, 'A', 6>(), HPM_PWM1_BASE, IOC_PA06_FUNC_CTL_PWM1_P_6, 6};

#define BOARD_HAS_USER_GPIO 1

inline constexpr AnalogGpioPin kGpioHardwareDescriptors[]{
    make_gpio_pin<gpiom_soc_gpio0, 'Y', 1>(),
    make_gpio_pin<gpiom_soc_gpio0, 'Y', 0>(),
    make_gpio_pin<gpiom_soc_gpio0, 'B', 9>(),
    make_gpio_pin<gpiom_soc_gpio0, 'B', 8>(),
};
static_assert(board::spec::kGpioDescriptors.size() == std::size(board::kGpioHardwareDescriptors));

void gpio_irq_handler(uint32_t port_index);

} // namespace librmcs::firmware::board
