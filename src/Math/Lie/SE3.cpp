// ------------------------------------------------------------------------------
// Project: Aetherion
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
#include <Aetherion/Config.h>
#include <Aetherion/Math/Lie/SE3.h>

namespace Aetherion::Math::Lie {

    // Instantiate the common scalars
    template struct SE3<double>;

#if AETHERION_HAS_AD
    template struct SE3<CppAD::AD<double>>;
#endif

} // namespace Aetherion::Math::Lie
