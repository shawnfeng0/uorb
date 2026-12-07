#include <umx_link/posix_transports.h>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace umx {
namespace link {

namespace {

bool SetNonBlocking(int fd) noexcept {
  if (fd < 0) return false;
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0) return false;
  return ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

speed_t ToTermiosBaud(uint32_t baud) noexcept {
  switch (baud) {
    case 9600u: return B9600;
    case 19200u: return B19200;
    case 38400u: return B38400;
    case 57600u: return B57600;
    case 115200u: return B115200;
    case 230400u: return B230400;
#ifdef B460800
    case 460800u: return B460800;
#endif
#ifdef B921600
    case 921600u: return B921600;
#endif
    default: return B115200;
  }
}

}  // namespace

// ============================================================================
// FdTransport
// ============================================================================

FdTransport::FdTransport(int fd, bool take_ownership) noexcept {
  (void)Attach(fd, take_ownership);
}

FdTransport::~FdTransport() noexcept { Close(); }

umx_err FdTransport::Attach(int fd, bool take_ownership) noexcept {
  return AttachPair(fd, fd, take_ownership);
}

umx_err FdTransport::AttachPair(int read_fd, int write_fd,
                                bool take_ownership) noexcept {
  Close();
  if (read_fd < 0 || write_fd < 0) return UMX_ERR_INVALID;
  if (!SetNonBlocking(read_fd) || !SetNonBlocking(write_fd)) {
    return UMX_ERR_IO;
  }
  read_fd_ = read_fd;
  write_fd_ = write_fd;
  owned_ = take_ownership;
  return UMX_OK;
}

umx_err FdTransport::OpenUart(const char *dev_path, uint32_t baudrate) noexcept {
  Close();
  if (!dev_path || dev_path[0] == '\0') return UMX_ERR_INVALID;
  const int fd = ::open(dev_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return UMX_ERR_IO;

  struct termios tio;
  ::memset(&tio, 0, sizeof(tio));
  if (::tcgetattr(fd, &tio) == 0) {
    ::cfmakeraw(&tio);
    const speed_t spd = ToTermiosBaud(baudrate);
    ::cfsetispeed(&tio, spd);
    ::cfsetospeed(&tio, spd);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    (void)::tcsetattr(fd, TCSANOW, &tio);
  }
  read_fd_ = fd;
  write_fd_ = fd;
  owned_ = true;
  return UMX_OK;
}

void FdTransport::Close() noexcept {
  if (owned_) {
    if (read_fd_ >= 0) ::close(read_fd_);
    if (write_fd_ >= 0 && write_fd_ != read_fd_) ::close(write_fd_);
  }
  read_fd_ = -1;
  write_fd_ = -1;
  owned_ = false;
}

size_t FdTransport::Write(const uint8_t *data, size_t len) noexcept {
  if (write_fd_ < 0 || !data || len == 0u) return 0u;
  const ssize_t n = ::write(write_fd_, data, len);
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

size_t FdTransport::Read(uint8_t *dst, size_t max_len) noexcept {
  if (read_fd_ < 0 || !dst || max_len == 0u) return 0u;
  const ssize_t n = ::read(read_fd_, dst, max_len);
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

// ============================================================================
// TcpTransport
// ============================================================================

TcpTransport::~TcpTransport() noexcept { Close(); }

umx_err TcpTransport::Listen(const char *ip, uint16_t port,
                             uint16_t *bound_port_out) noexcept {
  Close();
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return UMX_ERR_IO;

  int one = 1;
  (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  struct sockaddr_in addr;
  ::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (ip && ip[0] != '\0') {
    if (::inet_pton(AF_INET, ip, &addr.sin_addr) != 1) {
      ::close(fd);
      return UMX_ERR_INVALID;
    }
  } else {
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  }

  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0 ||
      ::listen(fd, 4) != 0) {
    ::close(fd);
    return UMX_ERR_IO;
  }

  if (bound_port_out) {
    socklen_t alen = sizeof(addr);
    if (::getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &alen) ==
        0) {
      *bound_port_out = ntohs(addr.sin_port);
    }
  }

  if (!SetNonBlocking(fd)) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  listen_fd_ = fd;
  return UMX_OK;
}

umx_err TcpTransport::Accept() noexcept {
  if (listen_fd_ < 0) return UMX_ERR_INVALID;
  const int cfd = ::accept(listen_fd_, nullptr, nullptr);
  if (cfd < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return UMX_ERR_EMPTY;
    return UMX_ERR_IO;
  }
  int one = 1;
  (void)::setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  if (!SetNonBlocking(cfd)) {
    ::close(cfd);
    return UMX_ERR_IO;
  }
  if (conn_fd_ >= 0) ::close(conn_fd_);
  conn_fd_ = cfd;
  return UMX_OK;
}

umx_err TcpTransport::Connect(const char *ip, uint16_t port) noexcept {
  Close();
  if (!ip || port == 0u) return UMX_ERR_INVALID;
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return UMX_ERR_IO;

  struct sockaddr_in addr;
  ::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, ip, &addr.sin_addr) != 1) {
    ::close(fd);
    return UMX_ERR_INVALID;
  }
  if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) !=
      0) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  int one = 1;
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  if (!SetNonBlocking(fd)) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  conn_fd_ = fd;
  return UMX_OK;
}

void TcpTransport::Close() noexcept {
  if (conn_fd_ >= 0) {
    ::close(conn_fd_);
    conn_fd_ = -1;
  }
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
}

size_t TcpTransport::Write(const uint8_t *data, size_t len) noexcept {
  if (conn_fd_ < 0 || !data || len == 0u) return 0u;
#ifdef MSG_NOSIGNAL
  const ssize_t n = ::send(conn_fd_, data, len, MSG_NOSIGNAL);
#else
  const ssize_t n = ::send(conn_fd_, data, len, 0);
#endif
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

size_t TcpTransport::Read(uint8_t *dst, size_t max_len) noexcept {
  if (conn_fd_ < 0 || !dst || max_len == 0u) return 0u;
  const ssize_t n = ::recv(conn_fd_, dst, max_len, 0);
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

// ============================================================================
// UdpTransport
// ============================================================================

UdpTransport::~UdpTransport() noexcept { Close(); }

umx_err UdpTransport::Bind(const char *local_ip, uint16_t local_port,
                           uint16_t *bound_port_out) noexcept {
  Close();
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return UMX_ERR_IO;

  struct sockaddr_in addr;
  ::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(local_port);
  if (local_ip && local_ip[0] != '\0') {
    if (::inet_pton(AF_INET, local_ip, &addr.sin_addr) != 1) {
      ::close(fd);
      return UMX_ERR_INVALID;
    }
  } else {
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  }

  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  if (bound_port_out) {
    socklen_t alen = sizeof(addr);
    if (::getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &alen) ==
        0) {
      *bound_port_out = ntohs(addr.sin_port);
    }
  }
  if (!SetNonBlocking(fd)) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  sock_fd_ = fd;
  peer_set_ = false;
  return UMX_OK;
}

umx_err UdpTransport::SetPeer(const char *peer_ip, uint16_t peer_port) noexcept {
  if (sock_fd_ < 0 || !peer_ip || peer_port == 0u) return UMX_ERR_INVALID;
  struct sockaddr_in addr;
  ::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(peer_port);
  if (::inet_pton(AF_INET, peer_ip, &addr.sin_addr) != 1) {
    return UMX_ERR_INVALID;
  }
  if (::connect(sock_fd_, reinterpret_cast<struct sockaddr *>(&addr),
                sizeof(addr)) != 0) {
    return UMX_ERR_IO;
  }
  peer_set_ = true;
  return UMX_OK;
}

void UdpTransport::Close() noexcept {
  if (sock_fd_ >= 0) {
    ::close(sock_fd_);
    sock_fd_ = -1;
  }
  peer_set_ = false;
}

size_t UdpTransport::Write(const uint8_t *data, size_t len) noexcept {
  if (sock_fd_ < 0 || !peer_set_ || !data || len == 0u) return 0u;
  const ssize_t n = ::send(sock_fd_, data, len, 0);
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

size_t UdpTransport::Read(uint8_t *dst, size_t max_len) noexcept {
  if (sock_fd_ < 0 || !dst || max_len == 0u) return 0u;
  const ssize_t n = ::recv(sock_fd_, dst, max_len, 0);
  return (n > 0) ? static_cast<size_t>(n) : 0u;
}

}  // namespace link
}  // namespace umx
