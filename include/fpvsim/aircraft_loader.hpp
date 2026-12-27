#pragma once

#include <fpvsim/aircraft.hpp>
#include <istream>

namespace fpvsim {

// Reads one versioned JSON document from a file or in-memory stream.
// Throws std::invalid_argument on malformed or inconsistent data.
[[nodiscard]] Aircraft load_aircraft(std::istream& input);

} // namespace fpvsim
