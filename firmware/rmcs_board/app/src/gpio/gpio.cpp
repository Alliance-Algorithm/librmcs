#include "board_app.hpp" // IWYU pragma: keep (optional BOARD_HAS_USER_GPIO)
#ifdef BOARD_HAS_USER_GPIO
# include <cstdint>

# include "firmware/rmcs_board/app/src/gpio/gpio.hpp"

namespace librmcs::firmware::board {

void gpio_irq_handler(uint32_t port_index) { gpio::gpio->handle_port_interrupt(port_index); }

} // namespace librmcs::firmware::board
#endif
