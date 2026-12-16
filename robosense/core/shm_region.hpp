// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Owns one mapped stream region. The writer creates (or adopts) "/dev/shm/<prefix>.<stream>";
// readers map it read-only.
#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>

#include "core/unique_fd.hpp"
#include "robosense/shm_layout.hpp"

namespace robosense {

inline std::string shm_name(const std::string& prefix, std::string_view stream) {
  return "/" + prefix + "." + std::string(stream);
}

template <class T>
class ShmWriter {
 public:
  // Adopts an existing region when its header matches this build's layout, so readers that
  // already mapped it keep working across a daemon restart and the sample count carries on.
  // A mismatching region (older schema) is unlinked and recreated; its readers then see a stale
  // heartbeat and reopen.
  explicit ShmWriter(const std::string& prefix) : name_(shm_name(prefix, shm::StreamTraits<T>::kName)) {
    UniqueFd fd(::shm_open(name_.c_str(), O_RDWR | O_CREAT, 0644));
    if (!fd) {
      throw std::runtime_error("shm_open " + name_ + ": " + std::strerror(errno));
    }
    struct stat st{};
    ::fstat(fd.get(), &st);
    bool adopt = static_cast<size_t>(st.st_size) == sizeof(shm::Region<T>);
    if (adopt) {
      map(fd.get());
      adopt = shm::header_matches(*region_);
    }
    if (!adopt) {
      mapping_.reset();
      region_ = nullptr;
      fd.reset();
      ::shm_unlink(name_.c_str());
      fd = UniqueFd(::shm_open(name_.c_str(), O_RDWR | O_CREAT | O_EXCL, 0644));
      if (!fd || ::ftruncate(fd.get(), sizeof(shm::Region<T>)) != 0) {
        throw std::runtime_error("create " + name_ + ": " + std::strerror(errno));
      }
      map(fd.get());
      new (region_) shm::Region<T>{};
      shm::init_header(*region_);
    }
    adopted_ = adopt;
  }

  shm::Region<T>& region() { return *region_; }
  [[nodiscard]] const std::string& name() const { return name_; }
  [[nodiscard]] bool adopted() const { return adopted_; }

 private:
  void map(int fd) {
    void* p = ::mmap(nullptr, sizeof(shm::Region<T>), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) {
      throw std::runtime_error("mmap " + name_ + ": " + std::strerror(errno));
    }
    mapping_ = Mapping(p, sizeof(shm::Region<T>));
    region_ = static_cast<shm::Region<T>*>(p);
  }

  std::string name_;
  Mapping mapping_;
  shm::Region<T>* region_ = nullptr;
  bool adopted_ = false;
};

template <class T>
class ShmReader {
 public:
  explicit ShmReader(const std::string& prefix) : name_(shm_name(prefix, shm::StreamTraits<T>::kName)) {
    UniqueFd fd(::shm_open(name_.c_str(), O_RDONLY, 0));
    if (!fd) {
      throw std::runtime_error("shm_open " + name_ + ": " + std::strerror(errno));
    }
    struct stat st{};
    ::fstat(fd.get(), &st);
    if (static_cast<size_t>(st.st_size) != sizeof(shm::Region<T>)) {
      throw std::runtime_error(name_ + ": size " + std::to_string(st.st_size) + " != expected " +
                               std::to_string(sizeof(shm::Region<T>)) + " (schema mismatch)");
    }
    void* p = ::mmap(nullptr, sizeof(shm::Region<T>), PROT_READ, MAP_SHARED, fd.get(), 0);
    if (p == MAP_FAILED) {
      throw std::runtime_error("mmap " + name_ + ": " + std::strerror(errno));
    }
    mapping_ = Mapping(p, sizeof(shm::Region<T>));
    region_ = static_cast<const shm::Region<T>*>(p);
    if (!shm::header_matches(*region_)) {
      throw std::runtime_error(name_ + ": header does not match this build's schema");
    }
  }

  [[nodiscard]] const shm::Region<T>& region() const { return *region_; }
  [[nodiscard]] const std::string& name() const { return name_; }

 private:
  std::string name_;
  Mapping mapping_;
  const shm::Region<T>* region_ = nullptr;
};

}  // namespace robosense
