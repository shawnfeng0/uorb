/**
 * @file posix_transports.h
 * Built-in POSIX ByteTransport adapters for umx_link:
 *   - FdTransport: UART (/dev/tty*), pipe, socketpair, PTY
 *   - TcpTransport: non-blocking TCP client/server stream
 *   - UdpTransport: non-blocking UDP peer datagram transport
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/types.h>
#include <umx_link/transport.h>

namespace umx {
namespace link {

/// Non-blocking POSIX file descriptor transport (UART, pipe, socketpair, PTY).
class FdTransport final : public ByteTransport {
 public:
  FdTransport() noexcept = default;
  explicit FdTransport(int fd, bool take_ownership = false) noexcept;
  ~FdTransport() noexcept override;

  FdTransport(const FdTransport &) = delete;
  FdTransport &operator=(const FdTransport &) = delete;

  /// Attach an existing fd (auto-enables O_NONBLOCK).
  umx_err Attach(int fd, bool take_ownership = false) noexcept;

  /// Attach separate read/write fds (e.g., paired POSIX pipes).
  umx_err AttachPair(int read_fd, int write_fd,
                     bool take_ownership = false) noexcept;

  /// Open a serial UART device (e.g. "/dev/ttyUSB0") in raw 8N1 non-blocking mode.
  umx_err OpenUart(const char *dev_path, uint32_t baudrate) noexcept;

  void Close() noexcept;

  bool valid() const noexcept { return read_fd_ >= 0 && write_fd_ >= 0; }
  int read_fd() const noexcept { return read_fd_; }
  int write_fd() const noexcept { return write_fd_; }

  size_t Write(const uint8_t *data, size_t len) noexcept override;
  size_t Read(uint8_t *dst, size_t max_len) noexcept override;

 private:
  int read_fd_{-1};
  int write_fd_{-1};
  bool owned_{false};
};

/// Non-blocking TCP stream transport (IPv4 loopback / LAN).
class TcpTransport final : public ByteTransport {
 public:
  TcpTransport() noexcept = default;
  ~TcpTransport() noexcept override;

  TcpTransport(const TcpTransport &) = delete;
  TcpTransport &operator=(const TcpTransport &) = delete;

  /// Bind and listen on `ip:port` (`port == 0` picks an ephemeral port).
  /// Call `Accept()` until a peer connects.
  umx_err Listen(const char *ip, uint16_t port,
                 uint16_t *bound_port_out = nullptr) noexcept;

  /// Non-blocking accept of one client connection. Returns UMX_ERR_EMPTY if none.
  umx_err Accept() noexcept;

  /// Connect to TCP server at `ip:port` (switches socket to O_NONBLOCK + TCP_NODELAY).
  umx_err Connect(const char *ip, uint16_t port) noexcept;

  void Close() noexcept;

  bool connected() const noexcept { return conn_fd_ >= 0; }
  int fd() const noexcept { return conn_fd_; }

  size_t Write(const uint8_t *data, size_t len) noexcept override;
  size_t Read(uint8_t *dst, size_t max_len) noexcept override;

 private:
  int listen_fd_{-1};
  int conn_fd_{-1};
};

/// Non-blocking UDP peer transport (connected or explicit peer address).
class UdpTransport final : public ByteTransport {
 public:
  UdpTransport() noexcept = default;
  ~UdpTransport() noexcept override;

  UdpTransport(const UdpTransport &) = delete;
  UdpTransport &operator=(const UdpTransport &) = delete;

  /// Bind local UDP socket on `local_ip:local_port` (`0` = ephemeral port).
  umx_err Bind(const char *local_ip, uint16_t local_port,
               uint16_t *bound_port_out = nullptr) noexcept;

  /// Connect UDP socket to remote peer `peer_ip:peer_port`.
  umx_err SetPeer(const char *peer_ip, uint16_t peer_port) noexcept;

  void Close() noexcept;

  bool valid() const noexcept { return sock_fd_ >= 0; }
  int fd() const noexcept { return sock_fd_; }

  size_t Write(const uint8_t *data, size_t len) noexcept override;
  size_t Read(uint8_t *dst, size_t max_len) noexcept override;

 private:
  int sock_fd_{-1};
  bool peer_set_{false};
};

}  // namespace link
}  // namespace umx
