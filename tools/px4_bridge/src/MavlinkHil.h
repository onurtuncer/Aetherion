// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The MAVLink messages of the PX4 simulator interface, and nothing else of
// MAVLink. This is the only file that includes the vendored headers (ADR-0008).

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#define MAVLINK_H
#define MAVLINK_STX 253
#define MAVLINK_ENDIAN MAVLINK_LITTLE_ENDIAN
#define MAVLINK_ALIGNED_FIELDS 1
#define MAVLINK_CRC_EXTRA 1
#define MAVLINK_COMMAND_24BIT 1
// Id, CRC seed, shortest and longest payload, flags, offsets of the target ids; sorted by id.
#define MAVLINK_MESSAGE_CRCS                                           \
    {                                                                  \
        { 0, 50, 9, 9, 0, 0, 0 },          /* HEARTBEAT */             \
            { 93, 47, 81, 81, 0, 0, 0 },   /* HIL_ACTUATOR_CONTROLS */ \
            { 107, 108, 64, 65, 0, 0, 0 }, /* HIL_SENSOR */            \
            { 113, 124, 36, 39, 0, 0, 0 }, /* HIL_GPS */               \
            { 115, 4, 64, 64, 0, 0, 0 },   /* HIL_STATE_QUATERNION */  \
    }

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#pragma GCC diagnostic ignored "-Wunused-function"
#elif defined(_MSC_VER)
#pragma warning(push, 0)
#endif
// clang-format off
#include <protocol.h>
#include <common/mavlink_msg_hil_actuator_controls.h>
#include <common/mavlink_msg_hil_gps.h>
#include <common/mavlink_msg_hil_sensor.h>
#include <common/mavlink_msg_hil_state_quaternion.h>
#include <minimal/mavlink_msg_heartbeat.h>
// clang-format on
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace Aetherion::Px4Bridge {

    using Bytes = std::vector<std::uint8_t>;

    /// The simulator's ids on the link, as PX4's own simulators use them.
    inline constexpr std::uint8_t kSystemId = 1;
    inline constexpr std::uint8_t kComponentId = 200;

    /// @brief Appends the wire form of a finalised message.
    inline void appendMessage(Bytes& out, const mavlink_message_t& message)
    {
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buffer{};
        const std::size_t n = mavlink_msg_to_send_buffer(buffer.data(), &message);
        out.insert(out.end(), buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
    }

    /// @brief Splits a byte stream into messages. One object per connection.
    class MessageParser final
    {
    public:
        /// @brief Calls @p use for every complete message in @p bytes.
        ///
        /// A message this file does not know is skipped. A known one with a
        /// wrong checksum is counted in corrupt().
        template <class Use>
        void feed(std::span<const std::uint8_t> bytes, const Use& use)
        {
            mavlink_message_t message{};
            mavlink_status_t ignored{};
            for (const std::uint8_t b : bytes) {
                const std::uint8_t framing = mavlink_frame_char_buffer(&m_buffer, &m_status, b, &message, &ignored);
                if (framing == MAVLINK_FRAMING_OK)
                    use(message);
                else if (framing == MAVLINK_FRAMING_BAD_CRC && mavlink_get_msg_entry(message.msgid) != nullptr)
                    ++m_corrupt;
            }
        }
        [[nodiscard]] std::size_t corrupt() const noexcept { return m_corrupt; }

    private:
        mavlink_message_t m_buffer{};
        mavlink_status_t m_status{};
        std::size_t m_corrupt{ 0 };
    };

} // namespace Aetherion::Px4Bridge
