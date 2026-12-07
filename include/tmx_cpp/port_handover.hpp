#pragma once
// Port handover between programs that use the same MCU, see
// port_handover.cpp.
#include <chrono>
#include <string>

namespace tmx_cpp {

// Only one program can use a port, it is locked when opened. A program that is
// willing to hand the port over to another program (like the OLED status
// daemon) writes its PID to this file while it uses the port.
std::string handover_file(const std::string &port);

// Ask the program in the handover file to release the port, and wait until it
// did. Returns true if the port was handed over.
bool request_port(const std::string &port,
                  std::chrono::milliseconds timeout =
                      std::chrono::milliseconds(10000));

} // namespace tmx_cpp
