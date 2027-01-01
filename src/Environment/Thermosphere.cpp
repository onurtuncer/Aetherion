// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2027, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Environment/Thermosphere.h>

#include <cmath>

namespace Aetherion::Environment {

    MarshallThermosphere::MarshallThermosphere(const SolarActivity& activity,
        std::chrono::sys_time<std::chrono::milliseconds> utc, DayCount count)
        : m_activity(activity)
        , m_base_K(383.0 + (3.32 * activity.f107Mean) + (1.8 * (activity.f107 - activity.f107Mean)))
        , m_geomagnetic_K(activity.ap + (100.0 * (1.0 - std::exp(-0.08 * activity.ap))))
    {
        if (!(activity.f107 > 0.0) || !(activity.f107Mean > 0.0) || !(activity.ap >= 0.0))
            throw std::invalid_argument("thermosphere: the solar flux must be positive and ap not negative");

        using namespace std::chrono;
        const auto inDays = [](auto span) { return duration<double, days::period>(span).count(); };
        const auto midnight = floor<days>(utc);
        m_days2000 = inDays(utc - (sys_days{ year{ 2000 } / January / 1 } + hours{ 12 }));
        m_dayOfYear = inDays(utc - sys_days{ year_month_day{ midnight }.year() / January / 1 });
        m_dayRuns = count == DayCount::SinceNewYear ? 1.0 : 0.0;
        if (count == DayCount::WholeDaysFromOne) m_dayOfYear = std::floor(m_dayOfYear) + 1.0;
        m_ofDay = inDays(utc - midnight);
    }

} // namespace Aetherion::Environment
