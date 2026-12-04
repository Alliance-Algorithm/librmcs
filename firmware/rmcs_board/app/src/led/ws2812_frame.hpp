#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace librmcs::firmware::led {

class Ws2812Frame {
public:
    static constexpr size_t kBitCount = 24;
    static constexpr uint32_t kBitRateHz = 800'000;
    using Words = std::array<uint32_t, kBitCount + 2>;

    static void write_data(
        Words& frame, uint8_t red, uint8_t green, uint8_t blue, uint32_t zero, uint32_t one) {
        // Reduce brightness, then transmit the GRB payload most significant bit first.
        constexpr uint8_t brightness_divisor = 8;
        const uint32_t grb = (static_cast<uint32_t>(green / brightness_divisor) << 16)
                           | (static_cast<uint32_t>(red / brightness_divisor) << 8)
                           | static_cast<uint32_t>(blue / brightness_divisor);
        for (size_t i = 0; i < kBitCount; ++i)
            frame[i + 1] = ((grb >> (kBitCount - 1 - i)) & 1U) != 0 ? one : zero;
    }
};

} // namespace librmcs::firmware::led
