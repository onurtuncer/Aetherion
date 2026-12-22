// Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT License-Filename: LICENSE
//
// Compatibility forwarding header (ADR-0001). The implementation moved to
// <Aetherion/Math/Scalar.h>, owned by the Aetherion::Math component. This path is kept for
// existing consumers; new code should include the Math path directly.
//
// The scalar helpers also moved namespace, from Aetherion::ODE::RKMK::Core to Aetherion::Math (ADR-0003,
// finding 4 of doc/adr/0003-inventory.rst). The using-declarations below keep the old qualified spellings
// (Aetherion::ODE::RKMK::Core::sqrt_s, ...) compiling for existing consumers. They live here, in the ODE-side
// shim, and not in Math, so Math never names ODE. Core is not aliased as a whole because it still holds the
// ODE-owned Newton, tableau and stage-packing code.

#pragma once

#include <Aetherion/Math/Scalar.h>

namespace Aetherion::ODE::RKMK::Core {

    using ::Aetherion::Math::is_cppad_ad;
    using ::Aetherion::Math::is_cppad_ad_v;

    using ::Aetherion::Math::abs_s;
    using ::Aetherion::Math::cos_s;
    using ::Aetherion::Math::sin_s;
    using ::Aetherion::Math::sqrt_s;

    using ::Aetherion::Math::condexp_ge;
    using ::Aetherion::Math::condexp_gt;
    using ::Aetherion::Math::condexp_le;
    using ::Aetherion::Math::condexp_lt;

    using ::Aetherion::Math::so3_ABC;
    using ::Aetherion::Math::so3_Qcoeffs;

} // namespace Aetherion::ODE::RKMK::Core
