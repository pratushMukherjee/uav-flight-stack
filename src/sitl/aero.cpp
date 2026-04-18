// aero.cpp — all implementation is inline in header; this file is left
// intentionally small so the library has a compilation unit tying symbols.
#include "fcs/sitl/aero.hpp"

namespace fcs {

// Forced symbol emission to keep linker happy across static-lib configs.
void aero_link_anchor(const Aero&) {}

} // namespace fcs
