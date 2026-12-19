// SPDX-License-Identifier: GPL-3.0-only
#include "host/eeprom_file.hpp"

#include "vi/board/serial_eeprom.hpp"

#include <cerrno>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <ios>
#include <llvm/Support/Error.h>
#include <llvm/Support/FileSystem.h>
#include <llvm/Support/raw_ostream.h>
#include <span>
#include <stdexcept>
#include <system_error>
#include <unistd.h>
#include <utility>
#include <vector>
#if defined(__APPLE__)
#include <sys/fcntl.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#endif

namespace lead_a1 {
namespace {

constexpr unsigned permissions =
    unsigned{llvm::sys::fs::owner_read} | unsigned{llvm::sys::fs::owner_write};

void check(llvm::Error error) {
  if (error) { throw std::runtime_error(llvm::toString(std::move(error))); }
}

void write_image(int descriptor, std::span<const std::byte> image) {
  llvm::raw_fd_ostream stream(descriptor, false);
  stream.write(reinterpret_cast<const char *>(image.data()), image.size());
  stream.flush();
  if (const auto error = stream.error()) {
    stream.clear_error();
    throw std::system_error(error, "Write EEPROM working copy");
  }
  if (::fsync(descriptor) != 0) {
    throw std::system_error(errno, std::generic_category(), "Sync EEPROM working copy");
  }
}

}

std::vector<std::byte> read_eeprom_image(const std::filesystem::path &path) {
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("The virtual EEPROM requires a readable 256 KiB image");
  }
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  const auto length = static_cast<std::streamoff>(SerialEeprom::size);
  if (!stream || stream.tellg() != length) {
    throw std::runtime_error("The virtual EEPROM requires a readable 256 KiB image");
  }
  std::vector<std::byte> data(SerialEeprom::size);
  stream.seekg(0);
  if (!stream.read(reinterpret_cast<char *>(data.data()), length)) {
    throw std::runtime_error("Cannot read the complete EEPROM image");
  }
  return data;
}

// The lock inode stays fixed when publication atomically replaces the image.
EepromFile::EepromFile(const std::filesystem::path &path)
    : path_(std::filesystem::canonical(path)),
      lock_(::open((path_.string() + ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, permissions)) {
  if (lock_ < 0) {
    throw std::system_error(errno, std::generic_category(), "Open EEPROM working-copy lock");
  }
  if (::flock(lock_, LOCK_EX | LOCK_NB) == 0) { return; }
  const int error = errno;
  static_cast<void>(::close(lock_));
  if (error == EWOULDBLOCK) { throw std::runtime_error("The EEPROM working copy is already open"); }
  throw std::system_error(error, std::generic_category(), "Lock EEPROM working copy");
}

EepromFile::~EepromFile() {
  static_cast<void>(::close(lock_));
}

std::vector<std::byte> EepromFile::load() const {
  return read_eeprom_image(path_);
}

void EepromFile::publish(std::span<const std::byte> image) const {
  if (image.size() != SerialEeprom::size) {
    throw std::invalid_argument("The EEPROM working copy requires a complete image");
  }
  const auto destination = path_.string();
  auto file = llvm::sys::fs::TempFile::create(destination + ".tmp-%%%%%%", permissions);
  if (!file) { check(file.takeError()); }
  try {
    write_image(file->FD, image);
  } catch (...) {
    llvm::consumeError(file->discard());
    throw;
  }
  check(file->keep(destination));
}

}
