#include "shared_memory.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>

#include "tools/logger.hpp"

namespace io::ipc
{
namespace
{
std::string errno_text(const std::string & what, const std::string & name, int error)
{
  return what + " '" + name + "': " + std::strerror(error);
}
}  // namespace

SharedMemory::SharedMemory(const std::string & name) : name_(name)
{
  fd_ = ::shm_open(name_.c_str(), O_RDWR | O_CREAT, 0660);
  if (fd_ < 0) throw std::runtime_error(errno_text("[IPC] shm_open failed for", name_, errno));

  int lock_result;
  do {
    lock_result = ::flock(fd_, LOCK_EX);
  } while (lock_result < 0 && errno == EINTR);
  if (lock_result < 0) {
    const int error = errno;
    ::close(fd_);
    fd_ = -1;
    throw std::runtime_error(errno_text("[IPC] flock failed for", name_, error));
  }

  const auto cleanup = [this]() {
    if (block_ != nullptr) {
      ::munmap(block_, sizeof(SharedBlock));
      block_ = nullptr;
    }
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  };

  struct stat st {};
  if (::fstat(fd_, &st) < 0) {
    const int error = errno;
    ::flock(fd_, LOCK_UN);
    cleanup();
    throw std::runtime_error(errno_text("[IPC] fstat failed for", name_, error));
  }

  const auto expected_size = static_cast<off_t>(sizeof(SharedBlock));
  if (st.st_size < expected_size && ::ftruncate(fd_, expected_size) < 0) {
    const int error = errno;
    ::flock(fd_, LOCK_UN);
    cleanup();
    throw std::runtime_error(errno_text("[IPC] ftruncate failed for", name_, error));
  }

  void * address = ::mmap(nullptr, sizeof(SharedBlock), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (address == MAP_FAILED) {
    const int error = errno;
    ::flock(fd_, LOCK_UN);
    cleanup();
    throw std::runtime_error(errno_text("[IPC] mmap failed for", name_, error));
  }
  block_ = static_cast<SharedBlock *>(address);

  const bool needs_init = st.st_size < expected_size || block_->header.magic != kMagic ||
                          block_->header.version != kVersion ||
                          block_->header.size != sizeof(SharedBlock);
  if (needs_init) {
    new (block_) SharedBlock{};
    block_->header.magic = kMagic;
    block_->header.version = kVersion;
    block_->header.size = static_cast<uint32_t>(sizeof(SharedBlock));
    block_->header.reserved = 0;
    initialized_ = true;
    tools::logger()->info(
      "[IPC] Created shared memory '{}' (magic=0x{:08X}, version={}, size={})", name_, kMagic,
      kVersion, sizeof(SharedBlock));
  }

  ::flock(fd_, LOCK_UN);
  if (!initialized_) {
    tools::logger()->info(
      "[IPC] Attached shared memory '{}' (version={}, size={})", name_, kVersion,
      sizeof(SharedBlock));
  }
}

SharedMemory::~SharedMemory()
{
  if (block_ != nullptr) {
    ::munmap(block_, sizeof(SharedBlock));
    block_ = nullptr;
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void SharedMemory::unlink(const std::string & name)
{
  if (::shm_unlink(name.c_str()) < 0 && errno != ENOENT) {
    throw std::runtime_error(errno_text("[IPC] shm_unlink failed for", name, errno));
  }
}

}  // namespace io::ipc
