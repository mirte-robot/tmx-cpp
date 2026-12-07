#pragma once
#include <chrono>
#include <future>
#include <string>

#include "tmx_cpp/modules/Module_t.hpp"

using namespace std::chrono_literals;

namespace tmx_cpp {

class SSD1306_module : public Module_type {
public:
  std::function<void(std::vector<uint8_t>)> send_module;
  /// @param flip Rotate the display content 180 degrees. Sent as an optional
  ///  third init byte; firmware that does not know it ignores it.
  SSD1306_module(uint8_t i2c_port, uint8_t address = 0x3C, uint8_t width = 128,
                 uint8_t height = 64, bool flip = false);

  enum OLED_MSG_TYPES : uint8_t {
    TEXT = 0,
    TEXT_DONE = 1,
    BINARY = 2,
    BINARY_DONE = 3,
    LAST_WORDS_START = 4,
    LAST_WORDS_TEXT = 5,
    LAST_WORDS_FINAL = 6,
    SHOW_LAST_WORDS = 7
  };

  virtual std::vector<uint8_t> init_data() override;
  virtual void data_callback(std::vector<uint8_t> data) override;
  // FIXME: Maybe give this a default implementation, since all implementations
  // are the same.
  virtual void attach_send_module(
      std::function<void(std::vector<uint8_t>)> send_module) override;

  bool send_text(std::string text, std::chrono::milliseconds timeout = 1000ms);
  bool send_image(uint8_t width, uint8_t height, uint8_t img_buffer[],
                  std::chrono::milliseconds timeout = 1000ms);

  /// "Last words": what the OLED shows once the computer is gone, for example
  ///  "You can switch off the robot now". The MCU shows them when it resets
  ///  the modules (after RESET_BOARD or when the pings stop) and at its next
  ///  boot. Nothing changes on the screen until then. Firmware that does not
  ///  know this message ignores it.
  /// @param logo Show the MIRTE logo (with the text below it). Only the logo
  ///  shows the boot screen with its counter.
  /// @param text Text to show, at most 150 characters. Empty for no text.
  void set_last_words(bool logo, const std::string &text = "");
  /// Optional second stage of the last words, shown when the computer is
  ///  completely down: at the very end of a shutdown it sends one more
  ///  RESET_BOARD. Call after set_last_words.
  void set_final_words(bool logo, const std::string &text = "");
  /// Show the last words (their first stage) right away, while the computer
  ///  still uses the MCU, e.g. at the start of a shutdown. Call after
  ///  set_last_words. Drawing anything after this replaces them.
  void show_last_words();

  /// The character limit of the OLED display.
  /// The firmware draws text with the 6x8 font (9 pixels per line): 7 lines of
  ///  21 characters on the 128x64 OLED, plus 6 newlines. Full lines are needed
  ///  to align text to the right.
  const uint8_t character_limit = 7 * 21 + 6;

private:
  void send_last_words_text(const std::string &text);

  uint8_t i2c_port;
  uint8_t address;
  bool flip;

  uint8_t width_;
  uint8_t height_;

  std::promise<std::vector<uint8_t>> text_promise;
  std::promise<std::vector<uint8_t>> binary_promise;
};

} // namespace tmx_cpp