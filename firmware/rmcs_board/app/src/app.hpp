#pragma once

#include "core/src/utility/immovable.hpp"
#include "firmware/rmcs_board/app/src/utility/lazy.hpp"

namespace librmcs::firmware {

class App : private core::utility::Immovable {
public:
    using Lazy = utility::Lazy<App>;

    App();

    [[noreturn]] void run();

private:
    static void init_user_button_and_switch_pins();
};

inline constinit App::Lazy app;

} // namespace librmcs::firmware
