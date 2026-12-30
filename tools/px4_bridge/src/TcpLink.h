// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// The only platform-specific code of the bridge: a TCP server for one client.
// PX4 is the client and connects to port 4560 + instance.

#pragma once

#include "Lockstep.h"

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace Aetherion::Px4Bridge {

    class TcpServer final
    {
    public:
        /// @param address Local IPv4 address. The link has no authentication, so
        ///                use anything but loopback deliberately.
        /// @param port    0 lets the system choose; see port().
        TcpServer(const std::string& address, std::uint16_t port);
        ~TcpServer();
        TcpServer(TcpServer&&) = delete;
        TcpServer& operator=(TcpServer&&) = delete;
        TcpServer(const TcpServer&) = delete;
        TcpServer& operator=(const TcpServer&) = delete;

        [[nodiscard]] std::uint16_t port() const noexcept { return m_port; }

        /// @throws LinkError if nobody connects in time.
        std::unique_ptr<Link> accept(std::chrono::milliseconds timeout);

    private:
        std::intptr_t m_socket;
        std::uint16_t m_port{ 0 };
    };

} // namespace Aetherion::Px4Bridge
