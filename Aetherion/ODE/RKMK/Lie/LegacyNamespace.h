// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Deprecated spelling of the Lie-group namespace, kept for code that still includes the Aetherion/ODE/RKMK/Lie/*.h
// forwarding headers.
//
// The groups are owned by the Math component (ADR-0001, ADR-0003) and live in Aetherion::Math::Lie. Before
// the move they sat in Aetherion::ODE::RKMK::Lie, which made Math appear to depend on the integrators. The alias
// below makes both spellings name the same namespace, so no existing consumer breaks; new code uses Aetherion::Math::Lie.
// The alias lives here, in the ODE-side shim, and not in Math, so Math never names ODE.

#pragma once

#include <Aetherion/Math/Lie/Math.h>

namespace Aetherion::ODE::RKMK {

    namespace Lie = ::Aetherion::Math::Lie;

} // namespace Aetherion::ODE::RKMK
