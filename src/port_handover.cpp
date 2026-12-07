// Port handover between programs that use the same MCU.
//
// The serial port is locked (flock) when it is opened, so only one program can
// use it at a time. The lock is released by the kernel when that program stops,
// even when it crashes.
//
// A program that only uses the port when nobody else needs it (like the OLED
// status daemon) writes its PID to the handover file. Any other program that
// wants the port sends it SIGUSR1, after which it closes the port and removes
// the file.
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <unistd.h>

#include <tmx_cpp/port_handover.hpp>

namespace tmx_cpp {

std::string handover_file(const std::string &port) {
  // Use the real device name, so /dev/serial/by-id/... and /dev/ttyUSB0 give
  // the same file.
  std::error_code ec;
  auto device = std::filesystem::canonical(port, ec);
  auto name = ec ? std::filesystem::path(port).filename()
                 : device.filename();
  return "/run/lock/tmx_" + name.string() + ".pid";
}

bool request_port(const std::string &port, std::chrono::milliseconds timeout) {
  auto file = handover_file(port);
  pid_t pid = 0;
  {
    std::ifstream in(file);
    if (!(in >> pid) || pid <= 0 || pid == getpid()) {
      return false; // nobody to ask
    }
  }
  if (kill(pid, SIGUSR1) != 0) {
    // That program is gone (or not ours), the port lock is released with it.
    return false;
  }
  std::cout << "TMX: asked process " << pid << " to release " << port
            << std::endl;

  auto start = std::chrono::steady_clock::now();
  while (std::filesystem::exists(file) &&
         std::chrono::steady_clock::now() - start < timeout) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (std::filesystem::exists(file)) {
    std::cout << "TMX: process " << pid << " did not release " << port
              << std::endl;
    return false;
  }
  // Closing the port resets the MCU, give it some time to boot again.
  std::this_thread::sleep_for(std::chrono::seconds(2));
  std::cout << "TMX: " << port << " was handed over" << std::endl;
  return true;
}

} // namespace tmx_cpp
