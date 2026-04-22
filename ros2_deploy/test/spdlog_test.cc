#include <spdlog/logger.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <iostream>
#include <memory>
#include <sstream>
#include <string>

namespace {

bool Contains(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

}  // namespace

int main() {
  std::ostringstream capture_stream;
  auto sink =
      std::make_shared<spdlog::sinks::ostream_sink_mt>(capture_stream);
  auto logger = std::make_shared<spdlog::logger>("spdlog_test", sink);

  logger->set_pattern("%v");
  logger->set_level(spdlog::level::info);

  auto previous_default_logger = spdlog::default_logger();
  spdlog::set_default_logger(logger);

  spdlog::debug("this debug message should be filtered");
  spdlog::info("spdlog info value = {}", 42);
  spdlog::warn("spdlog warn pair = ({}, {})", "left", "right");
  logger->flush();

  spdlog::set_default_logger(previous_default_logger);

  const std::string output = capture_stream.str();
  const bool debug_filtered =
      !Contains(output, "this debug message should be filtered");
  const bool info_logged = Contains(output, "spdlog info value = 42");
  const bool warn_logged =
      Contains(output, "spdlog warn pair = (left, right)");

  if (!debug_filtered || !info_logged || !warn_logged) {
    std::cerr << "spdlog test failed.\n";
    std::cerr << "Captured output:\n" << output << std::endl;
    return 1;
  }

  std::cout << "spdlog test passed." << std::endl;
  std::cout << output;
  return 0;
}
