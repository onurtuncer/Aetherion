// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Without AETHERION_ENABLE_TRACY the trace macros are statements that do
// nothing and leave their arguments alone (ADR-0017).

#include <catch2/catch_test_macros.hpp>

#include <Aetherion/Math/Trace.h>

#ifndef AETHERION_TRACY
TEST_CASE("Trace macros: compiled out, they do not evaluate their arguments", "[trace]")
{
    int evaluated = 0;
    if (evaluated == 0)
        AETHERION_TRACE_COUNT("count", ++evaluated); // a statement: usable without braces
    else
        ++evaluated;
    AETHERION_ZONE("zone");
    AETHERION_ZONE("a second one in the same scope is harmless here");
    AETHERION_ZONE_VALUE(++evaluated);
    AETHERION_FRAME_END("frame");
    CHECK(evaluated == 0);
}
#endif
