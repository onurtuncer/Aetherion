// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Trace zones for the Tracy profiler (ADR-0017). They exist only in a build with
// AETHERION_ENABLE_TRACY=ON. Otherwise each macro is an empty statement and its
// arguments are not evaluated. Names are string literals and values are counts:
// never put model data into a trace.

#pragma once

#ifdef AETHERION_TRACY

#include <tracy/Tracy.hpp>

/// Times the rest of the enclosing scope. At most one per scope.
#define AETHERION_ZONE(name) ZoneScopedN(name)
/// Attaches an unsigned number to the zone of this scope.
#define AETHERION_ZONE_VALUE(value) ZoneValue(static_cast<std::uint64_t>(value))
/// One sample of a counter.
#define AETHERION_TRACE_COUNT(name, value) TracyPlot(name, static_cast<std::int64_t>(value))
/// Marks the end of a frame, such as a communication step.
#define AETHERION_FRAME_END(name) FrameMarkNamed(name)

#else

#define AETHERION_ZONE(name) static_cast<void>(0)
#define AETHERION_ZONE_VALUE(value) static_cast<void>(0)
#define AETHERION_TRACE_COUNT(name, value) static_cast<void>(0)
#define AETHERION_FRAME_END(name) static_cast<void>(0)

#endif
