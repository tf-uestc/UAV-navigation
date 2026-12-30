// Test only. One private local shared-memory slot, alternately owned by parent and child.
// The synchronous pipe identifies each transfer. No shared object or ROS traffic.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <zlib.h>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

class Channel {
  static constexpr std::uint32_t capacity = 4194304;
  unsigned char* page_ = nullptr;
  std::uint32_t last_ = 0;
#ifdef _WIN32
  HANDLE handle_ = nullptr;
#endif

 public:
  bool attach() {
    char name[64];
#ifdef _WIN32
    constexpr auto prefix = "wnsm_";
#else
    constexpr auto prefix = "psm_";
#endif
    const auto n = std::strlen(prefix);
    if (std::fread(name, 1, sizeof(name), stdin) != sizeof(name) || name[63] != 0 ||
        std::strncmp(name, prefix, n) || !name[n] || std::strspn(name+n, "abcdef0123456789") !=
        std::strlen(name+n)) return false;
#ifdef _WIN32
    handle_ = OpenFileMappingA(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, name);
    if (!handle_) return false;
    page_ = static_cast<unsigned char*>(MapViewOfFile(handle_, FILE_MAP_READ | FILE_MAP_WRITE,
                                                     0, 0, capacity));
#else
    int fd = shm_open(("/"+std::string(name)).c_str(), O_RDWR, 0);
    if (fd < 0) return false;
    struct stat st;
    if (!fstat(fd, &st) && st.st_size == capacity) {
      void* p = mmap(nullptr, capacity, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
      if (p != MAP_FAILED) page_ = static_cast<unsigned char*>(p);
    }
    close(fd);
#endif
    return page_ && std::fwrite("TAP1", 1, 4, stdout) == 4 && !std::fflush(stdout);
  }

  bool read(void* rows, std::size_t bytes, std::size_t cells) {
    std::uint32_t in[4];
    if (std::fread(in, sizeof(in), 1, stdin) != 1 || !in[0] || in[0] != last_ + 1 ||
        in[1] != bytes || in[2] != cells || bytes > capacity || cells > capacity) return false;
    std::memcpy(rows, page_, bytes);
    last_ = in[0];
    return adler32(1, static_cast<const Bytef*>(rows), static_cast<uInt>(bytes)) == in[3];
  }

  bool reply(std::uint64_t nanos, const unsigned char* data, std::size_t n) {
    if (n > capacity) return false;
    if (n) std::memcpy(page_, data, n);
    const std::uint32_t out[] = {last_, static_cast<std::uint32_t>(n),
        static_cast<std::uint32_t>(adler32(1, data, static_cast<uInt>(n))), 0x31415054};
    return std::fwrite(&nanos, sizeof(nanos), 1, stdout) == 1 &&
           std::fwrite(out, sizeof(out), 1, stdout) == 1 && !std::fflush(stdout);
  }

  ~Channel() {
#ifdef _WIN32
    if (page_) UnmapViewOfFile(page_);
    if (handle_) CloseHandle(handle_);
#else
    if (page_) munmap(page_, capacity);
#endif
  }
};
