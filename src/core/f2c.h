#pragma once
/// @file f2c.h
/// @brief Minimal Fortran-to-C type definitions.
///        Replaces the legacy FIRA/F2C.H.
///
/// When ENABLE_LEGACY_FORTRAN is ON, the original F2C.h and the
/// LMDIF Fortran sources are compiled and linked. For now, this
/// provides the type aliases only.

namespace fira::legacy {

using integer    = int;
using doublereal = double;
using logical    = int;   // Fortran LOGICAL → C int (0=false, nonzero=true)

} // namespace fira::legacy
