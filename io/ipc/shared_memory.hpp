#ifndef IO__IPC__SHARED_MEMORY_HPP
#define IO__IPC__SHARED_MEMORY_HPP

#include <string>

#include "ipc_layout.hpp"

namespace io::ipc
{
// POSIX 共享内存映射，负责创建/打开、mmap 与首次初始化。
// 双方进程都可能先启动：用 flock 串行化初始化；magic/version/size 不匹配时会重置整块内存。
class SharedMemory
{
public:
  explicit SharedMemory(const std::string & name = kDefaultShmName);
  ~SharedMemory();

  SharedMemory(const SharedMemory &) = delete;
  SharedMemory & operator=(const SharedMemory &) = delete;

  SharedBlock * get() const { return block_; }
  const std::string & name() const { return name_; }
  bool initialized_by_this() const { return initialized_; }

  static void unlink(const std::string & name = kDefaultShmName);

private:
  std::string name_;
  int fd_{-1};
  SharedBlock * block_{nullptr};
  bool initialized_{false};
};

}  // namespace io::ipc

#endif  // IO__IPC__SHARED_MEMORY_HPP
