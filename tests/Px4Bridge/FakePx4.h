// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// A scripted PX4 peer: reads the simulator's messages and answers as PX4 v1.18
// does, stamping its controls with the time of the last HIL_SENSOR.

#pragma once

#include "Lockstep.h"

#include <functional>
#include <utility>
#include <vector>

namespace Px4BridgeTest {

    using namespace Aetherion::Px4Bridge;

    inline Bytes controlsBytes(std::uint64_t time_usec, bool armed, const std::vector<float>& outputs = {})
    {
        mavlink_hil_actuator_controls_t c{};
        c.time_usec = time_usec;
        c.flags = 1;
        c.mode = static_cast<std::uint8_t>(0x01 | (armed ? 0x80 : 0)); // custom mode, armed
        for (std::size_t i = 0; armed && i < outputs.size(); ++i) c.controls[i] = outputs[i];
        mavlink_message_t m{};
        mavlink_msg_hil_actuator_controls_encode(1, 1, &m, &c);
        Bytes out;
        appendMessage(out, m);
        return out;
    }

    class FakePx4 final : public Link
    {
    public:
        /// What to send back for the n-th HIL_SENSOR (from 1). Empty: no answer.
        using Script = std::function<Bytes(long n, const mavlink_hil_sensor_t&)>;
        explicit FakePx4(Script script)
            : m_script(std::move(script))
        {
        }

        void send(std::span<const std::uint8_t> bytes) override
        {
            if (gone) throw LinkError("the fake PX4 has gone");
            m_parser.feed(bytes, [&](const mavlink_message_t& m) {
                if (m.msgid == MAVLINK_MSG_ID_HIL_SENSOR) {
                    mavlink_hil_sensor_t s{};
                    mavlink_msg_hil_sensor_decode(&m, &s);
                    sensors.push_back(s);
                    const Bytes reply = m_script(static_cast<long>(sensors.size()), s);
                    m_pending.insert(m_pending.end(), reply.begin(), reply.end());
                } else if (m.msgid == MAVLINK_MSG_ID_HIL_GPS) {
                    mavlink_hil_gps_t g{};
                    mavlink_msg_hil_gps_decode(&m, &g);
                    fixes.push_back(g);
                }
            });
        }

        Bytes receive(std::chrono::milliseconds) override
        {
            if (gone) throw LinkError("the fake PX4 has gone");
            return std::exchange(m_pending, {});
        }

        bool gone{ false };
        std::vector<mavlink_hil_sensor_t> sensors;
        std::vector<mavlink_hil_gps_t> fixes;

    private:
        Script m_script;
        MessageParser m_parser;
        Bytes m_pending;
    };

} // namespace Px4BridgeTest
