// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "Lockstep.h"

#include <algorithm>
#include <format>

namespace Aetherion::Px4Bridge {

    StepClock::StepClock(std::uint32_t period_usec)
        : m_period(period_usec)
    {
        if (period_usec == 0) throw std::invalid_argument("the step must be longer than zero");
    }

    std::optional<ControlsMessage> Lockstep::exchange(std::uint64_t time_usec, std::span<const std::uint8_t> bytes)
    {
        using Clock = std::chrono::steady_clock;
        using std::chrono::milliseconds;
        constexpr std::uint8_t kArmed = 0x80; // MAV_MODE_FLAG_SAFETY_ARMED

        m_link->send(bytes);

        std::optional<ControlsMessage> reply;
        const auto take = [&](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) return;
            mavlink_hil_actuator_controls_t c{};
            mavlink_msg_hil_actuator_controls_decode(&message, &c);
            if (c.time_usec > time_usec)
                throw LockstepError(std::format("PX4 answered for t = {} us at t = {} us", c.time_usec, time_usec));
            if (c.time_usec < time_usec) {
                ++m_stale;
                return;
            }
            ControlsMessage m{ c.time_usec, {}, (c.mode & kArmed) != 0 };
            for (std::size_t i = 0; i < m.controls.size(); ++i) m.controls[i] = static_cast<double>(c.controls[i]);
            reply = m;
        };

        const auto deadline = Clock::now() + m_timeout;
        while (true) {
            const auto left = std::chrono::duration_cast<milliseconds>(deadline - Clock::now());
            const Bytes in = m_link->receive(m_locked ? std::max(left, milliseconds(0)) : milliseconds(0));
            const bool hadReplies = m_stale > 0;
            m_parser.feed(in, take);
            // The first reply may already be a step old. PX4's outputs run from now on.
            if (reply || (m_stale > 0 && !hadReplies)) m_locked = true;
            if (reply) return reply;
            if (!m_locked) return std::nullopt;
            if (in.empty() && Clock::now() >= deadline)
                throw LockstepError(std::format("no controls from PX4 for t = {:.3f} s within {} ms",
                    static_cast<double>(time_usec) / 1e6, m_timeout.count()));
        }
    }

    const char* to_string(Mode mode) noexcept
    {
        return mode == Mode::Px4 ? "PX4" : "HOLD";
    }

    std::optional<Mode> ModeSwitch::update(const std::optional<ControlsMessage>& reply)
    {
        const Mode next = reply && reply->armed ? Mode::Px4 : Mode::Hold;
        if (next == m_mode) return std::nullopt;
        m_mode = next;
        return next;
    }

} // namespace Aetherion::Px4Bridge
