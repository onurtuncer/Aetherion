// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include "TcpLink.h"

#include <algorithm>
#include <format>
#include <limits>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace Aetherion::Px4Bridge {

    namespace {

#ifdef _WIN32
        using Handle = SOCKET;
        constexpr int kSendFlags = 0;
        struct Winsock
        {
            Winsock()
            {
                WSADATA data;
                if (WSAStartup(MAKEWORD(2, 2), &data) != 0) throw LinkError("Winsock does not start");
            }
        };
        void startNetwork() { static const Winsock once; }
        int lastError() { return WSAGetLastError(); }
        bool interrupted() { return false; }
        void closeSocket(Handle s) { closesocket(s); }
        int pollOne(pollfd& p, int ms) { return WSAPoll(&p, 1, ms); }
#else
        using Handle = int;
        constexpr int kSendFlags = MSG_NOSIGNAL; // a closed peer is an error code, not a signal
        void startNetwork() {}
        int lastError() { return errno; }
        bool interrupted() { return errno == EINTR; }
        void closeSocket(Handle s) { ::close(s); }
        int pollOne(pollfd& p, int ms) { return ::poll(&p, 1, ms); }
#endif

        Handle handle(std::intptr_t s) { return static_cast<Handle>(s); }

        /// True if @p s has something to read (or has failed) within the timeout.
        bool readable(Handle s, std::chrono::milliseconds timeout)
        {
            pollfd p{};
            p.fd = s;
            p.events = POLLIN;
            const auto ms = std::min<long long>(timeout.count(), std::numeric_limits<int>::max());
            int n = pollOne(p, static_cast<int>(ms));
            while (n < 0 && interrupted()) n = pollOne(p, static_cast<int>(ms));
            if (n < 0) throw LinkError(std::format("waiting on the socket failed (error {})", lastError()));
            return n > 0;
        }

        class TcpLink final : public Link
        {
        public:
            explicit TcpLink(Handle s)
                : m_socket(s)
            {
                const int on = 1; // a step is one small packet each way: never wait to fill a segment
                setsockopt(m_socket, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&on), sizeof on);
            }
            ~TcpLink() override { closeSocket(m_socket); }
            TcpLink(TcpLink&&) = delete;
            TcpLink& operator=(TcpLink&&) = delete;
            TcpLink(const TcpLink&) = delete;
            TcpLink& operator=(const TcpLink&) = delete;

            void send(std::span<const std::uint8_t> bytes) override
            {
                while (!bytes.empty()) {
                    const auto n = ::send(m_socket, reinterpret_cast<const char*>(bytes.data()),
                        static_cast<int>(bytes.size()), kSendFlags);
                    if (n < 0 && interrupted()) continue;
                    if (n <= 0) throw LinkError(std::format("PX4 closed the connection (error {})", lastError()));
                    bytes = bytes.subspan(static_cast<std::size_t>(n));
                }
            }

            Bytes receive(std::chrono::milliseconds timeout) override
            {
                if (!readable(m_socket, timeout)) return {};
                Bytes buffer(8192);
                auto n = ::recv(m_socket, reinterpret_cast<char*>(buffer.data()), static_cast<int>(buffer.size()), 0);
                while (n < 0 && interrupted())
                    n = ::recv(m_socket, reinterpret_cast<char*>(buffer.data()), static_cast<int>(buffer.size()), 0);
                if (n <= 0) throw LinkError("PX4 closed the connection");
                buffer.resize(static_cast<std::size_t>(n));
                return buffer;
            }

        private:
            Handle m_socket;
        };

    } // namespace

    TcpServer::TcpServer(const std::string& address, std::uint16_t port)
    {
        startNetwork();
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_port = htons(port);
        if (inet_pton(AF_INET, address.c_str(), &local.sin_addr) != 1)
            throw LinkError(std::format("'{}' is not an IPv4 address", address));

        const Handle s = ::socket(AF_INET, SOCK_STREAM, 0);
        m_socket = static_cast<std::intptr_t>(s);
#ifdef _WIN32
        const bool created = s != INVALID_SOCKET;
#else
        const bool created = s >= 0;
        const int on = 1; // a new run may reuse the port of the last one at once
        if (created) setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
#endif
        if (!created) throw LinkError(std::format("no socket (error {})", lastError()));
        socklen_t size = sizeof local;
        if (::bind(s, reinterpret_cast<const sockaddr*>(&local), size) != 0 || ::listen(s, 1) != 0 ||
            ::getsockname(s, reinterpret_cast<sockaddr*>(&local), &size) != 0) {
            const int e = lastError();
            closeSocket(s);
            throw LinkError(std::format("cannot listen on {}:{} (error {}); is another simulator running?", address, port, e));
        }
        m_port = ntohs(local.sin_port);
    }

    TcpServer::~TcpServer()
    {
        closeSocket(handle(m_socket));
    }

    std::unique_ptr<Link> TcpServer::accept(std::chrono::milliseconds timeout)
    {
        if (!readable(handle(m_socket), timeout))
            throw LinkError(std::format("PX4 did not connect to port {} within {} s", m_port, timeout.count() / 1000));
        const Handle client = ::accept(handle(m_socket), nullptr, nullptr);
#ifdef _WIN32
        const bool ok = client != INVALID_SOCKET;
#else
        const bool ok = client >= 0;
#endif
        if (!ok) throw LinkError(std::format("accepting PX4's connection failed (error {})", lastError()));
        return std::make_unique<TcpLink>(client);
    }

} // namespace Aetherion::Px4Bridge
