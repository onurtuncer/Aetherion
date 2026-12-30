// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Included first by every header that records or evaluates automatic
// differentiation tapes at run time (ADR-0007). In an AD-free build such a
// header has no working fallback, so it stops here instead of failing later on
// a missing CppAD header.

#pragma once

#include <Aetherion/Config.h>

#if !AETHERION_HAS_AD
#error "This header needs automatic differentiation, but Aetherion was built with AETHERION_WITH_AD=OFF. Rebuild it with AETHERION_WITH_AD=ON, or use the explicit integrators (ExplicitRK4)."
#endif
