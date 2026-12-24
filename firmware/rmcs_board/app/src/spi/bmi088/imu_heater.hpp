#pragma once

namespace librmcs::firmware::board {

class ImuHeater {
public:
    static void init();
    static void poll();
    static void shutdown();
};

} // namespace librmcs::firmware::board
