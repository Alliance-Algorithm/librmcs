#pragma once

#include <cstdint>

namespace librmcs::firmware::ecat {

enum class StartupStatus : uint8_t { kPending, kReady, kFailed };

} // namespace librmcs::firmware::ecat
