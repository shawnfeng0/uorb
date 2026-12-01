#include <umx/region.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace umx {

namespace {

int FlockRetryIntr(int fd, int operation) noexcept {
  for (;;) {
    const int rc = ::flock(fd, operation);
    if (rc == 0 || errno != EINTR) {
      return rc;
    }
  }
}

const char *DefaultBaseDir() noexcept {
#if defined(__linux__)
  struct stat st {};
  if (::stat("/dev/shm", &st) == 0 && S_ISDIR(st.st_mode)) {
    return "/dev/shm/umx";
  }
  return "/tmp/umx";
#else
  return "/tmp/umx";
#endif
}

umx_err EnsureDirectoryExists(const char *dir_path) noexcept {
  if (!dir_path || dir_path[0] == '\0') {
    return UMX_ERR_INVALID;
  }
  char tmp[kMaxShmPathLength];
  const size_t len = ::strlen(dir_path);
  if (len == 0 || len >= sizeof(tmp)) {
    return UMX_ERR_INVALID;
  }
  ::memcpy(tmp, dir_path, len + 1);

  for (size_t i = 1; i <= len; ++i) {
    if (tmp[i] == '/' || tmp[i] == '\0') {
      const char saved = tmp[i];
      tmp[i] = '\0';
      if (::mkdir(tmp, 0777) != 0 && errno != EEXIST) {
        struct stat st {};
        if (::stat(tmp, &st) != 0 || !S_ISDIR(st.st_mode)) {
          return (errno == EACCES || errno == EPERM) ? UMX_ERR_PERMISSION
                                                     : UMX_ERR_IO;
        }
      }
      tmp[i] = saved;
    }
  }
  return UMX_OK;
}

/// Allocate backing physical pages so subsequent mmap writes cannot raise SIGBUS
/// if tmpfs / disk fills up.
umx_err PreallocateBackingPages(int fd, size_t size) noexcept {
  if (size == 0) {
    return UMX_ERR_INVALID;
  }
#if defined(__linux__)
  int rc = 0;
  do {
    rc = ::posix_fallocate(fd, 0, static_cast<off_t>(size));
  } while (rc == EINTR);
  if (rc == 0) {
    return UMX_OK;
  }
  if (rc == ENOSPC || rc == EFBIG || rc == EDQUOT || rc == ENOMEM) {
    return UMX_ERR_NO_MEM;
  }
  return UMX_ERR_IO;
#elif defined(__APPLE__)
  fstore_t store{};
  store.fst_flags = F_ALLOCATECONTIG;
  store.fst_posmode = F_PEOFPOSMODE;
  store.fst_offset = 0;
  store.fst_length = static_cast<off_t>(size);
  if (::fcntl(fd, F_PREALLOCATE, &store) == -1) {
    store.fst_flags = F_ALLOCATEALL;
    if (::fcntl(fd, F_PREALLOCATE, &store) == -1) {
      if (errno == ENOSPC || errno == EDQUOT || errno == EFBIG) {
        return UMX_ERR_NO_MEM;
      }
      // Note: tmpfs/ramfs variants on macOS may return ENOTSUP for F_PREALLOCATE;
      // fall through to ftruncate in that case.
    }
  }
  if (::ftruncate(fd, static_cast<off_t>(size)) != 0) {
    return (errno == ENOSPC || errno == EFBIG || errno == EDQUOT)
               ? UMX_ERR_NO_MEM
               : UMX_ERR_IO;
  }
  return UMX_OK;
#else
  if (::ftruncate(fd, static_cast<off_t>(size)) != 0) {
    return (errno == ENOSPC || errno == EFBIG) ? UMX_ERR_NO_MEM : UMX_ERR_IO;
  }
  return UMX_OK;
#endif
}

}  // namespace

ShmRegion::ShmRegion(ShmRegion &&other) noexcept
    : data_(other.data_), size_(other.size_), fd_(other.fd_) {
  ::memcpy(path_, other.path_, sizeof(path_));
  other.data_ = nullptr;
  other.size_ = 0;
  other.fd_ = -1;
  other.path_[0] = '\0';
}

ShmRegion &ShmRegion::operator=(ShmRegion &&other) noexcept {
  if (this != &other) {
    Close();
    data_ = other.data_;
    size_ = other.size_;
    fd_ = other.fd_;
    ::memcpy(path_, other.path_, sizeof(path_));
    other.data_ = nullptr;
    other.size_ = 0;
    other.fd_ = -1;
    other.path_[0] = '\0';
  }
  return *this;
}

umx_err ShmRegion::ResolveDomainDir(const ShmOpenOptions &opts, char *out_dir,
                                    size_t out_cap) noexcept {
  if (!out_dir || out_cap == 0) {
    return UMX_ERR_INVALID;
  }
  out_dir[0] = '\0';

  const char *base_dir = opts.base_dir;
  if (!base_dir || base_dir[0] == '\0') {
    base_dir = ::getenv("UMX_SHM_DIR");
  }
  if (!base_dir || base_dir[0] == '\0') {
    base_dir = DefaultBaseDir();
  }

  const char *domain = opts.domain;
  if (!domain || domain[0] == '\0') {
    domain = ::getenv("UMX_DOMAIN");
  }
  if (!domain || domain[0] == '\0') {
    domain = "default";
  }
  if (!ValidateDomainName(domain)) {
    return UMX_ERR_INVALID;
  }

  size_t base_len = ::strlen(base_dir);
  while (base_len > 1 && base_dir[base_len - 1] == '/') {
    --base_len;
  }

  const int n = ::snprintf(out_dir, out_cap, "%.*s/%s",
                           static_cast<int>(base_len), base_dir, domain);
  if (n < 0 || static_cast<size_t>(n) >= out_cap) {
    out_dir[0] = '\0';
    return UMX_ERR_INVALID;
  }
  return UMX_OK;
}

umx_err ShmRegion::ResolveTopicPath(const char *topic,
                                    const ShmOpenOptions &opts, char *out_path,
                                    size_t out_cap) noexcept {
  if (!out_path || out_cap == 0) {
    return UMX_ERR_INVALID;
  }
  out_path[0] = '\0';

  char filename[kMaxTopicLength + 8];
  if (!EncodeTopicFilename(topic, filename, sizeof(filename))) {
    return UMX_ERR_INVALID;
  }

  char dir_path[kMaxShmPathLength];
  const umx_err dir_err = ResolveDomainDir(opts, dir_path, sizeof(dir_path));
  if (dir_err != UMX_OK) {
    return dir_err;
  }

  const int n = ::snprintf(out_path, out_cap, "%s/%s", dir_path, filename);
  if (n < 0 || static_cast<size_t>(n) >= out_cap) {
    out_path[0] = '\0';
    return UMX_ERR_INVALID;
  }
  return UMX_OK;
}

umx_err ShmRegion::OpenOrCreate(const char *topic, size_t size,
                                const ShmOpenOptions &opts, ShmInitFn init_fn,
                                ShmVerifyFn verify_fn, void *cb_ctx,
                                ShmOpenOutcome *outcome) noexcept {
  if (size == 0) {
    return UMX_ERR_INVALID;
  }
  Close();
  if (outcome) {
    *outcome = ShmOpenOutcome{};
  }

  char full_path[kMaxShmPathLength];
  umx_err err = ResolveTopicPath(topic, opts, full_path, sizeof(full_path));
  if (err != UMX_OK) {
    return err;
  }

  // Ensure `<base_dir>/<domain>` directory hierarchy exists.
  char dir_path[kMaxShmPathLength];
  ::memcpy(dir_path, full_path, sizeof(full_path));
  char *last_slash = ::strrchr(dir_path, '/');
  if (!last_slash) {
    return UMX_ERR_INVALID;
  }
  *last_slash = '\0';
  err = EnsureDirectoryExists(dir_path);
  if (err != UMX_OK) {
    return err;
  }

  int open_flags = O_RDWR | O_CREAT;
#ifdef O_CLOEXEC
  open_flags |= O_CLOEXEC;
#endif
#ifdef O_NOFOLLOW
  open_flags |= O_NOFOLLOW;
#endif

  const int fd = ::open(full_path, open_flags, static_cast<mode_t>(opts.file_mode));
  if (fd < 0) {
    return (errno == EACCES || errno == EPERM) ? UMX_ERR_PERMISSION : UMX_ERR_IO;
  }

  // Retry loop handles the rare case where a concurrent creator holding LOCK_EX
  // crashes or aborts before initializing the file (leaving st_size == 0).
  for (int attempt = 0; attempt < 8; ++attempt) {
    // Step 1: Non-blocking probe for exclusive lock.
    // Succeeds IFF zero live endpoints currently hold LOCK_SH and no peer is
    // mid-initialization. Never blocks behind live readers/writers!
    if (FlockRetryIntr(fd, LOCK_EX | LOCK_NB) == 0) {
      struct stat st {};
      if (::fstat(fd, &st) != 0) {
        ::close(fd);
        return UMX_ERR_IO;
      }

      const bool is_fresh = (st.st_size == 0);
      const bool was_abandoned = !is_fresh;
      bool need_alloc = is_fresh;

      if (was_abandoned && static_cast<size_t>(st.st_size) != size) {
        if (!opts.recreate_if_abandoned_size_mismatch) {
          ::close(fd);
          return UMX_ERR_EXIST;
        }
        // Truncate in-place on the SAME inode (prevents split-brain with any
        // concurrent opener waiting on this inode's flock).
        if (::ftruncate(fd, 0) != 0) {
          ::close(fd);
          return UMX_ERR_IO;
        }
        need_alloc = true;
      }

      if (need_alloc) {
        (void)::fchmod(fd, static_cast<mode_t>(opts.file_mode));
        const umx_err alloc_err = PreallocateBackingPages(fd, size);
        if (alloc_err != UMX_OK) {
          if (::ftruncate(fd, 0) != 0) {
          }
          ::close(fd);
          return alloc_err;
        }
      }

      void *mapped = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
      if (mapped == MAP_FAILED) {
        ::close(fd);
        return UMX_ERR_IO;
      }

      if (init_fn) {
        const umx_err init_err = init_fn(mapped, size, was_abandoned, cb_ctx);
        if (init_err != UMX_OK) {
          ::munmap(mapped, size);
          if (is_fresh) {
            if (::ftruncate(fd, 0) != 0) {
            }
          }
          ::close(fd);
          return init_err;
        }
      }

      // Atomically downgrade LOCK_EX -> LOCK_SH on the same open file description
      // so waiting peers unblock and see this endpoint as alive.
      if (FlockRetryIntr(fd, LOCK_SH) != 0) {
        ::munmap(mapped, size);
        ::close(fd);
        return UMX_ERR_IO;
      }

      data_ = static_cast<uint8_t *>(mapped);
      size_ = size;
      fd_ = fd;
      ::memcpy(path_, full_path, sizeof(full_path));
      if (outcome) {
        outcome->created = is_fresh || need_alloc;
        outcome->was_abandoned = was_abandoned;
      }
      return UMX_OK;
    }

    if (errno != EWOULDBLOCK && errno != EAGAIN) {
      ::close(fd);
      return UMX_ERR_IO;
    }

    // Step 2: Either a creator is currently initializing under LOCK_EX (we will
    // block until it downgrades to LOCK_SH) or live peers already hold LOCK_SH
    // (returns immediately).
    if (FlockRetryIntr(fd, LOCK_SH) != 0) {
      ::close(fd);
      return UMX_ERR_IO;
    }

    struct stat st {};
    if (::fstat(fd, &st) != 0) {
      ::close(fd);
      return UMX_ERR_IO;
    }

    if (st.st_size == 0) {
      // Previous creator aborted or crashed before finishing initialization;
      // release LOCK_SH and retry to become the creator.
      (void)FlockRetryIntr(fd, LOCK_UN);
      pal::ThreadYield();
      continue;
    }

    if (static_cast<size_t>(st.st_size) != size) {
      ::close(fd);
      return UMX_ERR_EXIST;
    }

    void *mapped = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED) {
      ::close(fd);
      return UMX_ERR_IO;
    }

    if (verify_fn) {
      const umx_err ver_err = verify_fn(mapped, size, cb_ctx);
      if (ver_err != UMX_OK) {
        ::munmap(mapped, size);
        ::close(fd);
        return ver_err;
      }
    }

    data_ = static_cast<uint8_t *>(mapped);
    size_ = size;
    fd_ = fd;
    ::memcpy(path_, full_path, sizeof(full_path));
    if (outcome) {
      outcome->created = false;
      outcome->was_abandoned = false;
    }
    return UMX_OK;
  }

  ::close(fd);
  return UMX_ERR_BUSY;
}

umx_err ShmRegion::OpenExisting(const char *topic, const ShmOpenOptions &opts,
                                ShmVerifyFn verify_fn, void *cb_ctx,
                                bool read_only) noexcept {
  Close();

  char full_path[kMaxShmPathLength];
  const umx_err err = ResolveTopicPath(topic, opts, full_path, sizeof(full_path));
  if (err != UMX_OK) {
    return err;
  }

  int open_flags = read_only ? O_RDONLY : O_RDWR;
#ifdef O_CLOEXEC
  open_flags |= O_CLOEXEC;
#endif
#ifdef O_NOFOLLOW
  open_flags |= O_NOFOLLOW;
#endif

  const int fd = ::open(full_path, open_flags);
  if (fd < 0) {
    if (errno == ENOENT) {
      return UMX_ERR_NOT_FOUND;
    }
    return (errno == EACCES || errno == EPERM) ? UMX_ERR_PERMISSION : UMX_ERR_IO;
  }

  if (FlockRetryIntr(fd, LOCK_SH) != 0) {
    ::close(fd);
    return UMX_ERR_IO;
  }

  struct stat st {};
  if (::fstat(fd, &st) != 0) {
    ::close(fd);
    return UMX_ERR_IO;
  }
  if (st.st_size <= 0) {
    ::close(fd);
    return UMX_ERR_NOT_FOUND;
  }

  const size_t mapped_size = static_cast<size_t>(st.st_size);
  const int prot = read_only ? PROT_READ : (PROT_READ | PROT_WRITE);
  void *mapped = ::mmap(nullptr, mapped_size, prot, MAP_SHARED, fd, 0);
  if (mapped == MAP_FAILED) {
    ::close(fd);
    return UMX_ERR_IO;
  }

  if (verify_fn) {
    const umx_err ver_err = verify_fn(mapped, mapped_size, cb_ctx);
    if (ver_err != UMX_OK) {
      ::munmap(mapped, mapped_size);
      ::close(fd);
      return ver_err;
    }
  }

  data_ = static_cast<uint8_t *>(mapped);
  size_ = mapped_size;
  fd_ = fd;
  ::memcpy(path_, full_path, sizeof(full_path));
  return UMX_OK;
}

void ShmRegion::Close() noexcept {
  if (data_ && size_ > 0) {
    ::munmap(data_, size_);
  }
  if (fd_ >= 0) {
    ::close(fd_);  // Kernel automatically releases our LOCK_SH
  }
  data_ = nullptr;
  size_ = 0;
  fd_ = -1;
  path_[0] = '\0';
}

umx_err ShmRegion::UnlinkTopic(const char *topic,
                               const ShmOpenOptions &opts) noexcept {
  char full_path[kMaxShmPathLength];
  const umx_err err = ResolveTopicPath(topic, opts, full_path, sizeof(full_path));
  if (err != UMX_OK) {
    return err;
  }

  // Refuse to unlink if any live endpoint currently holds LOCK_SH/LOCK_EX.
  const int fd = ::open(full_path, O_RDWR);
  if (fd < 0) {
    return (errno == ENOENT) ? UMX_ERR_NOT_FOUND : UMX_ERR_IO;
  }
  if (FlockRetryIntr(fd, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd);
    return UMX_ERR_BUSY;
  }
  const int unlink_rc = ::unlink(full_path);
  ::close(fd);
  if (unlink_rc != 0 && errno != ENOENT) {
    return UMX_ERR_IO;
  }
  return UMX_OK;
}

}  // namespace umx
