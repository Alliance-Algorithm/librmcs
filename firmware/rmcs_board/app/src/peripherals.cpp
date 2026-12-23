#include "firmware/rmcs_board/app/src/peripherals.hpp"

#include <cstdint>

#include <librmcs/data/datas.hpp>

#include "board_app.hpp"
#ifdef BOARD_ENABLE_IMU_HEATER
# include "firmware/rmcs_board/app/src/spi/bmi088/imu_heater.hpp"
#endif
#include "firmware/rmcs_board/app/src/can/can.hpp"
#ifdef BOARD_HAS_USER_GPIO
# include <librmcs/spec/gpio.hpp>

# include "firmware/rmcs_board/app/src/gpio/gpio.hpp"
#endif
#include "firmware/rmcs_board/app/src/spi/bmi088/accel.hpp"
#include "firmware/rmcs_board/app/src/spi/bmi088/gyro.hpp"
#include "firmware/rmcs_board/app/src/spi/bmi088/temperature.hpp"
#include "firmware/rmcs_board/app/src/uart/uart.hpp"
#include "firmware/rmcs_board/app/src/uart/uart_ports.hpp"

namespace librmcs::firmware {

void Peripherals::init() {
    for (auto& can : can::can_array)
        can.init();

#ifdef BOARD_UART_DBUS
    board::uart_dbus.init();
#endif
    for (auto& board_uart : board::uart_array)
        board_uart.init();

#ifdef BOARD_HAS_USER_GPIO
    gpio::gpio.init();
#endif

    spi::bmi088::accelerometer.init();
    spi::bmi088::gyroscope.init();
    spi::bmi088::temperature.init();
#ifdef BOARD_ENABLE_IMU_HEATER
    board::imu_heater.init();
#endif

#ifdef BOARD_RS4850
    board::rs4850.init();
#endif
#ifdef BOARD_RS4851
    board::rs4851.init();
#endif
}

void Peripherals::poll() {
    for (auto& board_uart : board::uart_array)
        board_uart->try_transmit();
#ifdef BOARD_RS4850
    board::rs4850->try_transmit();
#endif
#ifdef BOARD_RS4851
    board::rs4851->try_transmit();
#endif
#ifdef BOARD_HAS_USER_GPIO
    gpio::gpio->poll_periodic_input_samples();
#endif
#ifdef BOARD_ENABLE_IMU_HEATER
    board::imu_heater->poll();
#endif
}

void Peripherals::shutdown() {
#ifdef BOARD_ENABLE_IMU_HEATER
    if (auto* heater = board::imu_heater.try_get())
        heater->shutdown();
#endif
}

bool Peripherals::write_uart(data::DataId id, const data::UartDataView& data) {
    switch (id) {
    case data::DataId::kUart0: board::uart_array[0]->handle_downlink(data); return true;
    case data::DataId::kUart1: board::uart_array[1]->handle_downlink(data); return true;
#ifdef BOARD_UART2
    case data::DataId::kUart2: board::uart_array[2]->handle_downlink(data); return true;
#endif
#ifdef BOARD_UART3
    case data::DataId::kUart3: board::uart_array[3]->handle_downlink(data); return true;
#endif
#ifdef BOARD_RS4850
    case data::DataId::kRs4850: board::rs4850->handle_downlink(data); return true;
#endif
#ifdef BOARD_RS4851
    case data::DataId::kRs4851: board::rs4851->handle_downlink(data); return true;
#endif
    default: return false;
    }
}

bool Peripherals::configure_uart(data::DataId id, const data::UartConfigView& data) {
    // Pro and Lite accept the field for a known port even with a missing or zero baud rate.
    const auto configure = [&data](uart::Uart::Lazy& port) {
        return port->handle_config(data) || !board::kRejectInvalidUartConfig;
    };

    switch (id) {
#ifdef BOARD_UART_DBUS
    case data::DataId::kUartDbusConfig: return configure(board::uart_dbus);
#endif
    case data::DataId::kUart0Config: return configure(board::uart_array[0]);
    case data::DataId::kUart1Config: return configure(board::uart_array[1]);
#ifdef BOARD_UART2
    case data::DataId::kUart2Config: return configure(board::uart_array[2]);
#endif
#ifdef BOARD_UART3
    case data::DataId::kUart3Config: return configure(board::uart_array[3]);
#endif
#ifdef BOARD_RS4850
    case data::DataId::kRs4850Config: return configure(board::rs4850);
#endif
#ifdef BOARD_RS4851
    case data::DataId::kRs4851Config: return configure(board::rs4851);
#endif
    default: return false;
    }
}

#ifdef BOARD_HAS_USER_GPIO
bool Peripherals::write_gpio_digital(uint8_t channel_index, const data::GpioDigitalDataView& data) {
    if (data.timestamp_quarter_us.has_value())
        return false;
    if (channel_index >= board::spec::kGpioDescriptors.size())
        return false;

    const auto& gpio_descriptor = board::spec::kGpioDescriptors[channel_index];
    if (!gpio_descriptor.supports(spec::GpioCapability::kDigitalWrite))
        return false;

    gpio::gpio->handle_digital_write(channel_index, data);
    return true;
}

bool Peripherals::write_gpio_analog(uint8_t channel_index, const data::GpioAnalogDataView& data) {
    if (channel_index >= board::spec::kGpioDescriptors.size())
        return false;

    const auto& gpio_descriptor = board::spec::kGpioDescriptors[channel_index];
    if (!gpio_descriptor.supports(spec::GpioCapability::kAnalogWrite))
        return false;

    gpio::gpio->handle_analog_write(channel_index, data);
    return true;
}

bool Peripherals::configure_gpio_digital(
    uint8_t channel_index, const data::GpioReadConfigView& data) {
    if (channel_index >= board::spec::kGpioDescriptors.size())
        return false;

    const auto& gpio_descriptor = board::spec::kGpioDescriptors[channel_index];
    if (!data.supported(gpio_descriptor))
        return false;

    gpio::gpio->handle_digital_read(channel_index, data);
    return true;
}
#else
bool Peripherals::write_gpio_digital(uint8_t, const data::GpioDigitalDataView&) { return false; }

bool Peripherals::write_gpio_analog(uint8_t, const data::GpioAnalogDataView&) { return false; }

bool Peripherals::configure_gpio_digital(uint8_t, const data::GpioReadConfigView&) { return false; }
#endif

} // namespace librmcs::firmware
