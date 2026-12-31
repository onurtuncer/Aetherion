// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Time and lockstep with PX4 (ADR-0008). The simulator owns time: HIL_SENSOR
// sets PX4's clock, and PX4 v1.18 stamps HIL_ACTUATOR_CONTROLS with it. A reply
// therefore belongs to exactly one step.

#pragma once

#include "ActuatorMap.h"
#include "MavlinkHil.h"

#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>

namespace Aetherion::Px4Bridge {

    /// @brief Simulation time as a step count, so that it never accumulates an error.
    class StepClock final
    {
    public:
        explicit StepClock(std::uint32_t period_usec);

        [[nodiscard]] std::uint64_t time_usec(long k) const noexcept { return static_cast<std::uint64_t>(k) * m_period; }
        [[nodiscard]] double seconds(long k) const noexcept { return static_cast<double>(time_usec(k)) / 1e6; }
        [[nodiscard]] double period_s() const noexcept { return m_period / 1e6; }

    private:
        std::uint32_t m_period;
    };

    /// @brief The byte stream to PX4.
    class Link
    {
    public:
        Link() = default;
        Link(const Link&) = delete;
        Link& operator=(const Link&) = delete;
        Link(Link&&) = delete;
        Link& operator=(Link&&) = delete;
        virtual ~Link() = default;

        /// @throws LinkError if the peer has gone.
        virtual void send(std::span<const std::uint8_t> bytes) = 0;
        /// @brief What has arrived, waiting up to @p timeout for the first byte.
        ///        Empty on a timeout.
        /// @throws LinkError if the peer has gone.
        virtual Bytes receive(std::chrono::milliseconds timeout) = 0;
    };

    struct LinkError : std::runtime_error
    {
        using std::runtime_error::runtime_error;
    };
    /// @brief PX4 did not answer a step in time, or answered for the future.
    struct LockstepError : std::runtime_error
    {
        using std::runtime_error::runtime_error;
    };

    struct ControlsMessage
    {
        std::uint64_t time_usec{ 0 };
        Controls controls{};
        bool armed{ false };
    };

    class Lockstep final
    {
    public:
        /// @param timeout Longest wall-clock wait for the reply to a step.
        Lockstep(Link& link, std::chrono::milliseconds timeout)
            : m_link(&link)
            , m_timeout(timeout)
        {
        }

        /// @brief Sends the bytes of the step stamped @p time_usec and returns
        ///        PX4's reply to it.
        ///
        /// PX4 does not answer until its outputs run. Until the first reply this
        /// returns nothing and does not wait; after it, every step waits.
        /// A late reply to an earlier step is dropped and counted.
        /// @throws LockstepError on a timeout or a reply stamped after @p time_usec.
        std::optional<ControlsMessage> exchange(std::uint64_t time_usec, std::span<const std::uint8_t> bytes);

        [[nodiscard]] bool locked() const noexcept { return m_locked; }
        [[nodiscard]] long staleReplies() const noexcept { return m_stale; }
        [[nodiscard]] std::size_t corruptMessages() const noexcept { return m_parser.corrupt(); }

    private:
        Link* m_link;
        std::chrono::milliseconds m_timeout;
        MessageParser m_parser;
        bool m_locked{ false };
        long m_stale{ 0 };
    };

    enum class Mode : std::uint8_t
    {
        Hold, ///< The profile's hold controller flies; PX4's outputs are ignored.
        Px4   ///< PX4 is armed and flies.
    };
    [[nodiscard]] const char* to_string(Mode mode) noexcept;

    /// @brief Who flies the next step. Arming hands over, disarming hands back.
    class ModeSwitch final
    {
    public:
        /// @return The new mode if it changed.
        std::optional<Mode> update(const std::optional<ControlsMessage>& reply);
        [[nodiscard]] Mode mode() const noexcept { return m_mode; }

    private:
        Mode m_mode{ Mode::Hold };
    };

} // namespace Aetherion::Px4Bridge
