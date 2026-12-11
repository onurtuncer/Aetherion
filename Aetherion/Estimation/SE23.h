// Project: Aetherion Copyright (c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT License-Filename: LICENSE
//
// SE_2(3) as seen by the estimator. The group itself is defined by the Math component in
// <Aetherion/Math/SE23.h>, namespace Aetherion::ODE::RKMK::Lie (ADR-0001). This header keeps the historical name
// Aetherion::Estimation::SE23 alive as an alias of the same type, so existing code that spells it that way is unchanged.

#pragma once

#include <Aetherion/Math/SE23.h>

namespace Aetherion::Estimation {

    template <class S>
    using SE23 = ODE::RKMK::Lie::SE23<S>;

} // namespace Aetherion::Estimation
