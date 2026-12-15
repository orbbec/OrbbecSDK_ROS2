/*******************************************************************************
 * Copyright (c) 2026 Orbbec 3D Technology, Inc
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *******************************************************************************/

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <vector>

#include "libobsensor/ObSensor.hpp"
#include "orbbec_camera/utils.h"

namespace {
constexpr char kDocumentationUrl[] =
    "https://orbbec.github.io/OrbbecSDK_ROS2/en/source/camera_devices/6_benchmark/"
    "firmware_update_tool.html";

constexpr int kProgressLogBucketPercent = 25;
constexpr int kFirmwareLogDrainDelaySec = 5;

void waitForFirmwareLogDrain(const rclcpp::Logger &logger) {
  RCLCPP_INFO(logger, "Waiting %d seconds to keep firmware log alive...",
              kFirmwareLogDrainDelaySec);
  std::this_thread::sleep_for(std::chrono::seconds(kFirmwareLogDrainDelaySec));
}

bool isSdkLogEnabled(const std::string &log_level) {
  return orbbec_camera::obLogSeverityFromString(log_level) != OBLogSeverity::OB_LOG_SEVERITY_OFF;
}

struct CliArgs {
  std::string serial_number;
  std::string usb_port;
  std::string device_ip;
  int device_port = 8090;
  std::string firmware_path;
  std::string preset_path;
  int reconnect_timeout_sec = 120;
  int reconnect_poll_ms = 1000;
  std::string sdk_log_level = "off";
  bool continue_on_error = false;
  bool used_deprecated_upgrade_firmware = false;
  bool used_deprecated_preset_firmware_path = false;
  bool help = false;
};

struct FirmwareUpdateResult {
  bool success = false;
  bool need_reupdate = false;
  bool retryable = true;
  bool reboot_command_sent = false;
  OBFwUpdateState final_state = STAT_START;
  std::chrono::steady_clock::time_point reboot_started_at;
  std::string error_message;
};

struct DeviceIdentity {
  std::string serial_number;
  std::string uid;
  std::string ip_address;
  bool is_network = false;
  bool is_gmsl = false;
};

std::string trim(std::string value) {
  const auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
  return value;
}

bool parseInt(const std::string &value, int &out) {
  try {
    size_t consumed = 0;
    const int parsed = std::stoi(value, &consumed);
    if (consumed != value.size()) {
      return false;
    }
    out = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

std::vector<std::string> splitCsv(const std::string &value) {
  std::vector<std::string> result;
  std::stringstream ss(value);
  std::string segment;
  while (std::getline(ss, segment, ',')) {
    segment = trim(segment);
    if (!segment.empty()) {
      result.push_back(segment);
    }
  }
  return result;
}

void printUsage() {
  std::cout
      << "Usage:\n"
      << "ros2 run orbbec_camera firmware_update_tool --\\\n"
      << "      [--serial_number SN[,SN2...]]\\\n"
      << "      [--firmware_path /path/to/firmware.bin]\\\n"
      << "      [--preset_path /path/a.bin,/path/b.bin]\\\n"
      << "      [--continue_on_error]\\\n"
      << "      [--sdk_log_level debug]\n\n"
      << "Parameters:\n"
      << "  --serial_number SN[,SN2...]   Target serial number(s). Supports comma-separated "
         "values.\n"
      << "  --firmware_path PATH          Firmware image file path for firmware update.\n"
      << "  --preset_path PATH[,PATH2...] Preset file path(s), comma-separated.\n"
      << "  --continue_on_error           Continue with next target if one device update fails.\n"
      << "  --sdk_log_level LEVEL         SDK file log level: debug/info/warn/error/fatal/off "
         "(default: off).\n"
      << "Examples:\n"
      << "  ros2 run orbbec_camera firmware_update_tool -- \\\n"
      << "      --preset_path /path/to/preset.bin \\\n"
      << "      --sdk_log_level debug\n"
      << "Notes:\n"
      << "  1) At least one of --firmware_path / --preset_path must be provided.\n"
      << "  2) If multiple devices are connected, specify target by serial/usb/ip to avoid wrong "
         "updates.\n"
      << "  3) Repeating --serial_number or passing comma-separated values enables sequential "
         "batch update.\n\n"
      << "Documentation:\n"
      << "  " << kDocumentationUrl << "\n";
}

bool parseArgs(int argc, char **argv, CliArgs &args, std::string &error) {
  auto appendSerialNumbers = [&](const std::string &value) {
    auto list = splitCsv(value);
    if (list.empty()) {
      return;
    }

    std::stringstream ss;
    if (!args.serial_number.empty()) {
      ss << args.serial_number << ",";
    }
    for (size_t i = 0; i < list.size(); ++i) {
      if (i > 0) {
        ss << ",";
      }
      ss << list[i];
    }
    args.serial_number = ss.str();
  };

  for (int i = 1; i < argc; ++i) {
    const std::string current = argv[i];
    if (current == "-h" || current == "--help") {
      args.help = true;
      return true;
    }

    if (current.rfind("--serial_number=", 0) == 0) {
      appendSerialNumbers(current.substr(std::strlen("--serial_number=")));
      continue;
    }
    if (current == "--serial_number") {
      if (++i >= argc) {
        error = "--serial_number requires a value";
        return false;
      }
      appendSerialNumbers(argv[i]);
      continue;
    }

    if (current.rfind("--usb_port=", 0) == 0) {
      args.usb_port = current.substr(std::strlen("--usb_port="));
      continue;
    }
    if (current == "--usb_port") {
      if (++i >= argc) {
        error = "--usb_port requires a value";
        return false;
      }
      args.usb_port = argv[i];
      continue;
    }

    if (current.rfind("--device_ip=", 0) == 0) {
      args.device_ip = current.substr(std::strlen("--device_ip="));
      continue;
    }
    if (current == "--device_ip") {
      if (++i >= argc) {
        error = "--device_ip requires a value";
        return false;
      }
      args.device_ip = argv[i];
      continue;
    }

    if (current.rfind("--device_port=", 0) == 0) {
      if (!parseInt(current.substr(std::strlen("--device_port=")), args.device_port)) {
        error = "--device_port expects an integer";
        return false;
      }
      continue;
    }
    if (current == "--device_port") {
      if (++i >= argc || !parseInt(argv[i], args.device_port)) {
        error = "--device_port expects an integer";
        return false;
      }
      continue;
    }

    if (current.rfind("--firmware_path=", 0) == 0) {
      args.firmware_path = current.substr(std::strlen("--firmware_path="));
      continue;
    }
    if (current == "--firmware_path") {
      if (++i >= argc) {
        error = "--firmware_path requires a value";
        return false;
      }
      args.firmware_path = argv[i];
      continue;
    }

    if (current.rfind("--upgrade_firmware=", 0) == 0) {
      args.firmware_path = current.substr(std::strlen("--upgrade_firmware="));
      args.used_deprecated_upgrade_firmware = true;
      continue;
    }
    if (current == "--upgrade_firmware") {
      if (++i >= argc) {
        error = "--upgrade_firmware requires a value";
        return false;
      }
      args.firmware_path = argv[i];
      args.used_deprecated_upgrade_firmware = true;
      continue;
    }

    if (current.rfind("--preset_path=", 0) == 0) {
      args.preset_path = current.substr(std::strlen("--preset_path="));
      continue;
    }
    if (current == "--preset_path") {
      if (++i >= argc) {
        error = "--preset_path requires a value";
        return false;
      }
      args.preset_path = argv[i];
      continue;
    }

    if (current.rfind("--preset_firmware_path=", 0) == 0) {
      args.preset_path = current.substr(std::strlen("--preset_firmware_path="));
      args.used_deprecated_preset_firmware_path = true;
      continue;
    }
    if (current == "--preset_firmware_path") {
      if (++i >= argc) {
        error = "--preset_firmware_path requires a value";
        return false;
      }
      args.preset_path = argv[i];
      args.used_deprecated_preset_firmware_path = true;
      continue;
    }

    if (current.rfind("--reconnect_timeout_sec=", 0) == 0) {
      if (!parseInt(current.substr(std::strlen("--reconnect_timeout_sec=")),
                    args.reconnect_timeout_sec)) {
        error = "--reconnect_timeout_sec expects an integer";
        return false;
      }
      continue;
    }
    if (current == "--reconnect_timeout_sec") {
      if (++i >= argc || !parseInt(argv[i], args.reconnect_timeout_sec)) {
        error = "--reconnect_timeout_sec expects an integer";
        return false;
      }
      continue;
    }

    if (current.rfind("--reconnect_poll_ms=", 0) == 0) {
      if (!parseInt(current.substr(std::strlen("--reconnect_poll_ms=")), args.reconnect_poll_ms)) {
        error = "--reconnect_poll_ms expects an integer";
        return false;
      }
      continue;
    }
    if (current == "--reconnect_poll_ms") {
      if (++i >= argc || !parseInt(argv[i], args.reconnect_poll_ms)) {
        error = "--reconnect_poll_ms expects an integer";
        return false;
      }
      continue;
    }

    if (current == "--continue_on_error") {
      args.continue_on_error = true;
      continue;
    }

    if (current.rfind("--sdk_log_level=", 0) == 0) {
      args.sdk_log_level = current.substr(std::strlen("--sdk_log_level="));
      continue;
    }
    if (current == "--sdk_log_level") {
      if (++i >= argc) {
        error = "--sdk_log_level requires a value";
        return false;
      }
      args.sdk_log_level = argv[i];
      continue;
    }

    error = "Unknown argument: " + current;
    return false;
  }

  const int selected_by = (!args.serial_number.empty() ? 1 : 0) + (!args.usb_port.empty() ? 1 : 0) +
                          (!args.device_ip.empty() ? 1 : 0);
  if (selected_by > 1) {
    error = "Only one selector can be used at a time: serial_number / usb_port / device_ip";
    return false;
  }

  if (args.device_port <= 0 || args.device_port > 65535) {
    error = "--device_port must be in range 1-65535";
    return false;
  }

  if (args.reconnect_timeout_sec <= 0) {
    error = "--reconnect_timeout_sec must be > 0";
    return false;
  }

  if (args.reconnect_poll_ms <= 0) {
    error = "--reconnect_poll_ms must be > 0";
    return false;
  }

  if (args.firmware_path.empty() && args.preset_path.empty()) {
    error = "At least one action is required: --firmware_path or --preset_path";
    return false;
  }

  const auto log_severity = orbbec_camera::obLogSeverityFromString(args.sdk_log_level);
  if (log_severity == OBLogSeverity::OB_LOG_SEVERITY_OFF && args.sdk_log_level != "off" &&
      args.sdk_log_level != "none") {
    error = "--sdk_log_level expects one of: debug, info, warn, error, fatal, off";
    return false;
  }

  return true;
}

std::vector<std::string> splitPresetPaths(const std::string &path_arg) {
  return splitCsv(path_arg);
}

bool isRegularFilePath(const std::string &path) {
  struct stat st = {};
  return !path.empty() && ::stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

const char *stateToString(OBFwUpdateState state) {
  switch (state) {
    case STAT_VERIFY_SUCCESS:
      return "Image file verification success";
    case STAT_FILE_TRANSFER:
      return "File transfer in progress";
    case STAT_DONE:
      return "Update completed";
    case STAT_DONE_REBOOT_AND_REUPDATE:
      return "Update completed, requires reboot and reupdate";
    case STAT_DONE_WITH_DUPLICATES:
      return "Update completed, duplicated presets were ignored";
    case STAT_IN_PROGRESS:
      return "Update in progress";
    case STAT_START:
      return "Starting the update";
    case STAT_VERIFY_IMAGE:
      return "Verifying image file";
    default:
      return "Unknown status or error";
  }
}

bool isBootDeviceName(const std::string &name) {
  std::string lower = name;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return lower == "boot" || lower.find("boot") != std::string::npos;
}

std::string safeString(const char *value) { return value == nullptr ? "" : value; }

DeviceIdentity getDeviceIdentity(const std::shared_ptr<ob::DeviceInfo> &device_info) {
  DeviceIdentity identity;
  identity.serial_number = safeString(device_info->getSerialNumber());
  identity.uid = safeString(device_info->getUid());
  const auto connection_type = safeString(device_info->getConnectionType());
  identity.is_network = connection_type == "Ethernet";
  identity.is_gmsl = connection_type == "GMSL2";
  if (identity.is_network) {
    identity.ip_address = safeString(device_info->getIpAddress());
  }
  return identity;
}

void logRebootReconnectElapsed(const rclcpp::Logger &logger, const FirmwareUpdateResult &result,
                               const char *stage) {
  if (!result.reboot_command_sent) {
    return;
  }
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::steady_clock::now() - result.reboot_started_at)
                              .count();
  RCLCPP_INFO(logger, "[%s] Device recovery check completed in %lld ms", stage,
              static_cast<long long>(elapsed_ms));
}

void printUpdateProgress(const std::string &task, OBFwUpdateState state, const char *message,
                         uint8_t percent) {
  std::cout << "[" << task << "] " << static_cast<uint32_t>(percent) << "% | "
            << stateToString(state) << " | " << (message != nullptr ? message : "") << std::endl;
}

void logCurrentPresetList(const rclcpp::Logger &logger, const std::shared_ptr<ob::Device> &device,
                          const char *stage) {
  try {
    auto preset_list = device->getAvailablePresetList();
    if (!preset_list) {
      RCLCPP_INFO(logger, "[%s] Current preset list is empty or unavailable", stage);
      return;
    }

    const uint32_t count = preset_list->getCount();
    RCLCPP_INFO(logger, "[%s] Current preset count: %u", stage, count);
    for (uint32_t i = 0; i < count; ++i) {
      const char *version = nullptr;
      try {
        version = preset_list->getDepthWorkModeVersion(i);
      } catch (...) {
        // Older firmware can enumerate presets without exposing version information.
      }
      if (version == nullptr || version[0] == '\0') {
        RCLCPP_INFO(logger, "[%s] Preset[%u]: %s", stage, i, preset_list->getName(i));
      } else {
        RCLCPP_INFO(logger, "[%s] Preset[%u]: %s (%s)", stage, i, preset_list->getName(i), version);
      }
    }
  } catch (const ob::Error &e) {
    RCLCPP_WARN(logger, "[%s] Failed to query preset list: %s", stage,
                orbbec_camera::formatObErrorWithStatus(e).c_str());
  } catch (const std::exception &e) {
    RCLCPP_WARN(logger, "[%s] Failed to query preset list: %s", stage, e.what());
  }
}

std::shared_ptr<ob::Device> selectDeviceFromList(const std::shared_ptr<ob::DeviceList> &list,
                                                 const CliArgs &args) {
  const uint32_t count = list->getCount();
  if (count == 0) {
    throw std::runtime_error("No device found");
  }

  if (!args.serial_number.empty()) {
    for (uint32_t i = 0; i < count; ++i) {
      try {
        if (list->getSerialNumber(i) == args.serial_number) {
          return list->getDevice(i, OB_DEVICE_DEFAULT_ACCESS);
        }
      } catch (const ob::Error &) {
        continue;
      }
    }
    throw std::runtime_error("Device not found by serial_number: " + args.serial_number);
  }

  if (!args.usb_port.empty()) {
    auto device = list->getDeviceByUid(args.usb_port.c_str(), OB_DEVICE_DEFAULT_ACCESS);
    if (!device) {
      throw std::runtime_error("Device not found by usb_port(uid): " + args.usb_port);
    }
    return device;
  }

  if (count == 1) {
    return list->getDevice(0, OB_DEVICE_DEFAULT_ACCESS);
  }

  throw std::runtime_error("Multiple devices detected without explicit selector");
}

bool enableFirmwareLog(const rclcpp::Logger &logger, const std::shared_ptr<ob::Device> &device) {
  try {
    device->enableFirmwareLog(true);
    RCLCPP_INFO(logger, "Firmware log enabled.");
    return true;
  } catch (const ob::Error &e) {
    RCLCPP_WARN(logger, "Failed to enable firmware log: %s",
                orbbec_camera::formatObErrorWithStatus(e).c_str());
  } catch (const std::exception &e) {
    RCLCPP_WARN(logger, "Failed to enable firmware log: %s", e.what());
  }
  return false;
}

std::shared_ptr<ob::Device> connectDevice(const rclcpp::Logger &logger,
                                          const std::shared_ptr<ob::Context> &ctx,
                                          const CliArgs &args) {
  std::shared_ptr<ob::Device> device;
  if (!args.device_ip.empty()) {
    RCLCPP_INFO(logger, "Connecting network device %s:%d", args.device_ip.c_str(),
                args.device_port);
    device = ctx->createNetDevice(args.device_ip.c_str(), static_cast<uint16_t>(args.device_port),
                                  OB_DEVICE_DEFAULT_ACCESS);
  } else {
    auto list = ctx->queryDeviceList();
    device = selectDeviceFromList(list, args);
  }

  return device;
}

bool matchesDeviceIdentity(const std::shared_ptr<ob::DeviceList> &list, uint32_t index,
                           const DeviceIdentity &identity) {
  if (!identity.serial_number.empty()) {
    try {
      if (safeString(list->getSerialNumber(index)) == identity.serial_number) {
        return true;
      }
    } catch (const ob::Error &) {
    }
  }

  if (!identity.uid.empty()) {
    try {
      if (safeString(list->getUid(index)) == identity.uid) {
        return true;
      }
    } catch (const ob::Error &) {
    }
  }

  if (identity.is_network && identity.serial_number.empty() && identity.uid.empty() &&
      !identity.ip_address.empty()) {
    try {
      return safeString(list->getIpAddress(index)) == identity.ip_address;
    } catch (const ob::Error &) {
    }
  }
  return false;
}

std::shared_ptr<ob::Device> findEnumeratedDevice(const std::shared_ptr<ob::DeviceList> &list,
                                                 const DeviceIdentity &identity) {
  for (uint32_t i = 0; i < list->getCount(); ++i) {
    try {
      if (matchesDeviceIdentity(list, i, identity)) {
        return list->getDevice(i, OB_DEVICE_DEFAULT_ACCESS);
      }
    } catch (const ob::Error &) {
      continue;
    }
  }
  return nullptr;
}

std::shared_ptr<ob::Device> waitForReconnect(const rclcpp::Logger &logger,
                                             const std::shared_ptr<ob::Context> &ctx,
                                             const CliArgs &args, const DeviceIdentity &identity,
                                             bool require_non_boot = false,
                                             bool require_reboot_transition = false) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(args.reconnect_timeout_sec);
  bool reboot_transition_observed = !require_reboot_transition || identity.is_gmsl;
  while (std::chrono::steady_clock::now() < deadline) {
    try {
      auto list = ctx->queryDeviceList();
      auto device = findEnumeratedDevice(list, identity);
      if (device) {
        auto device_info = device->getDeviceInfo();
        const std::string name = device_info->getName();
        const std::string serial = device_info->getSerialNumber();
        const bool is_boot = isBootDeviceName(name);
        if (!reboot_transition_observed) {
          if (is_boot) {
            reboot_transition_observed = true;
            RCLCPP_INFO(logger, "Device entered boot stage: %s (%s)", name.c_str(), serial.c_str());
          } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(args.reconnect_poll_ms));
            continue;
          }
        }
        if (require_non_boot && is_boot) {
          RCLCPP_INFO(logger, "Device is still in boot stage, waiting for normal mode...");
          std::this_thread::sleep_for(std::chrono::milliseconds(args.reconnect_poll_ms));
          continue;
        }
        if (identity.is_gmsl) {
          if (!identity.serial_number.empty() && serial != identity.serial_number) {
            throw std::runtime_error("Device serial number changed during recovery");
          }
          if (safeString(device_info->getFirmwareVersion()).empty()) {
            RCLCPP_INFO(logger, "GMSL firmware version is not ready, retrying...");
            std::this_thread::sleep_for(std::chrono::milliseconds(args.reconnect_poll_ms));
            continue;
          }
          // DeviceInfo may be cached. This public property performs a live device
          // protocol read; one complete response is sufficient to confirm access.
          OBDeviceTemperature temperature{};
          uint32_t data_size = sizeof(temperature);
          device->getStructuredData(OB_STRUCT_DEVICE_TEMPERATURE,
                                    reinterpret_cast<uint8_t *>(&temperature), &data_size);
          if (data_size != sizeof(temperature)) {
            throw std::runtime_error("Incomplete device temperature response during recovery");
          }
          if (std::chrono::steady_clock::now() >= deadline) {
            break;
          }
          RCLCPP_INFO(logger, "GMSL device responded successfully: %s (%s)", name.c_str(),
                      serial.c_str());
        } else {
          RCLCPP_INFO(logger, "Device reconnected: %s (%s)", name.c_str(), serial.c_str());
        }
        return device;
      }
      reboot_transition_observed = true;
    } catch (const ob::Error &e) {
      reboot_transition_observed = true;
      RCLCPP_WARN(logger, "Device recovery check failed (SDK): %s",
                  orbbec_camera::formatObErrorWithStatus(e).c_str());
    } catch (const std::exception &e) {
      reboot_transition_observed = true;
      RCLCPP_WARN(logger, "Device recovery check failed: %s", e.what());
    } catch (...) {
      reboot_transition_observed = true;
      RCLCPP_WARN(logger, "Device recovery check failed: unknown error");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(args.reconnect_poll_ms));
  }

  throw std::runtime_error(identity.is_gmsl ? "Timeout waiting for GMSL device response"
                                            : "Timeout waiting for device reconnection");
}

std::shared_ptr<ob::Device> waitForReconnectUntil(
    const rclcpp::Logger &logger, const std::shared_ptr<ob::Context> &ctx, const CliArgs &args,
    const DeviceIdentity &identity, bool require_non_boot,
    const std::chrono::steady_clock::time_point &deadline, bool require_reboot_transition = false) {
  const auto now = std::chrono::steady_clock::now();
  if (now >= deadline) {
    throw std::runtime_error(identity.is_gmsl ? "Timeout waiting for GMSL device response"
                                              : "Timeout waiting for device reconnection");
  }

  const auto remaining_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
  CliArgs bounded_args = args;
  bounded_args.reconnect_timeout_sec = std::max(1, static_cast<int>((remaining_ms + 999) / 1000));
  bounded_args.reconnect_poll_ms =
      std::max(100, std::min(bounded_args.reconnect_poll_ms, static_cast<int>(remaining_ms)));
  return waitForReconnect(logger, ctx, bounded_args, identity, require_non_boot,
                          require_reboot_transition);
}

bool updatePresetFirmware(const rclcpp::Logger &logger, const std::shared_ptr<ob::Device> &device,
                          const std::string &path_arg, bool firmware_log_enabled,
                          std::string *error_message = nullptr) {
  auto set_error = [&](const std::string &message) {
    if (error_message != nullptr) {
      *error_message = message;
    }
  };

  if (path_arg.empty()) {
    return true;
  }

  logCurrentPresetList(logger, device, "before preset update");

  auto paths = splitPresetPaths(path_arg);
  if (paths.empty()) {
    set_error("preset_path is empty after parsing");
    return false;
  }
  if (paths.size() > 255) {
    set_error("Too many preset files: " + std::to_string(paths.size()) + ", maximum is 255");
    return false;
  }

  const uint8_t count = static_cast<uint8_t>(paths.size());
  std::unique_ptr<char[]> raw_file_paths(new char[static_cast<size_t>(count) * OB_PATH_MAX]{});
  auto *file_paths = reinterpret_cast<char(*)[OB_PATH_MAX]>(raw_file_paths.get());

  for (uint8_t i = 0; i < count; ++i) {
    if (!isRegularFilePath(paths[i])) {
      set_error("Preset file not found: " + paths[i]);
      return false;
    }
    if (paths[i].size() >= OB_PATH_MAX) {
      set_error("Preset path too long: " + paths[i]);
      return false;
    }
    std::strncpy(file_paths[i], paths[i].c_str(), OB_PATH_MAX - 1);
    file_paths[i][OB_PATH_MAX - 1] = '\0';
    RCLCPP_INFO(logger, "Preset file[%d]: %s", static_cast<int>(i), file_paths[i]);
  }

  OBFwUpdateState final_state = STAT_START;
  OBFwUpdateState last_logged_state = STAT_START;
  int last_logged_bucket = -1;
  RCLCPP_INFO(logger, "Start updating optional depth presets...");

  device->updateOptionalDepthPresets(
      file_paths, count,
      [&final_state, &last_logged_state, &last_logged_bucket](
          OBFwUpdateState state, const char *message, uint8_t percent) {
        final_state = state;

        const int bucket = static_cast<int>(percent) / kProgressLogBucketPercent;
        const bool first_log = (last_logged_bucket < 0);
        const bool state_changed = (!first_log && state != last_logged_state);
        const bool bucket_changed = (!first_log && bucket != last_logged_bucket);
        const bool is_boundary = (percent == 0 || percent == 100);

        if (first_log || state_changed || bucket_changed || is_boundary) {
          printUpdateProgress("preset", state, message, percent);
          last_logged_state = state;
          last_logged_bucket = bucket;
        }
      });

  if (final_state == STAT_DONE || final_state == STAT_DONE_WITH_DUPLICATES) {
    logCurrentPresetList(logger, device, "after preset update");
    if (firmware_log_enabled) {
      waitForFirmwareLogDrain(logger);
    }
    RCLCPP_INFO(logger, "Preset update succeeded.");
    return true;
  }

  set_error("Preset update ended with state: " + std::to_string(static_cast<int>(final_state)));
  return false;
}

FirmwareUpdateResult updateFirmware(const rclcpp::Logger &logger,
                                    const std::shared_ptr<ob::Device> &device,
                                    const std::string &firmware_path, bool firmware_log_enabled) {
  FirmwareUpdateResult result;
  if (firmware_path.empty()) {
    result.success = true;
    return result;
  }

  if (!isRegularFilePath(firmware_path)) {
    result.retryable = false;
    result.error_message = "Firmware file not found: " + firmware_path;
    return result;
  }

  RCLCPP_INFO(logger, "Start firmware update from: %s", firmware_path.c_str());
  OBFwUpdateState last_logged_state = STAT_START;
  int last_logged_bucket = -1;
  device->updateFirmware(
      firmware_path.c_str(),
      [&result, &last_logged_state, &last_logged_bucket](OBFwUpdateState state, const char *message,
                                                         uint8_t percent) {
        result.final_state = state;

        const int bucket = static_cast<int>(percent) / kProgressLogBucketPercent;
        const bool first_log = (last_logged_bucket < 0);
        const bool state_changed = (!first_log && state != last_logged_state);
        const bool bucket_changed = (!first_log && bucket != last_logged_bucket);
        const bool is_boundary = (percent == 0 || percent == 100);

        if (first_log || state_changed || bucket_changed || is_boundary) {
          printUpdateProgress("firmware", state, message, percent);
          last_logged_state = state;
          last_logged_bucket = bucket;
        }
      },
      false);

  if (result.final_state == STAT_DONE || result.final_state == STAT_DONE_REBOOT_AND_REUPDATE) {
    result.success = true;
    result.need_reupdate = (result.final_state == STAT_DONE_REBOOT_AND_REUPDATE);
  }

  if (!result.success) {
    result.error_message = "Firmware update failed with state: " +
                           std::to_string(static_cast<int>(result.final_state));
    return result;
  }

  if (firmware_log_enabled) {
    waitForFirmwareLogDrain(logger);
  }
  const bool is_gmsl = safeString(device->getDeviceInfo()->getConnectionType()) == "GMSL2";
  RCLCPP_INFO(logger, "Rebooting device after firmware update...");
  result.reboot_started_at = std::chrono::steady_clock::now();
  device->reboot();
  result.reboot_command_sent = true;
  RCLCPP_INFO(logger, "Device reboot command sent.");
  if (is_gmsl) {
    RCLCPP_INFO(logger, "Waiting 1 second for GMSL device recovery...");
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  return result;
}

}  // namespace

int main(int argc, char **argv) {
  CliArgs args;
  std::string parse_error;
  if (!parseArgs(argc, argv, args, parse_error)) {
    std::cerr << "Argument error: " << parse_error << std::endl;
    printUsage();
    return 1;
  }
  if (args.help) {
    printUsage();
    return 0;
  }

  rclcpp::init(argc, argv);
  auto logger = rclcpp::get_logger("firmware_update_tool");

  try {
    const auto sdk_log_path =
        orbbec_camera::configureObSdkLoggerForTool("firmware_update_tool", args.sdk_log_level);
    if (!sdk_log_path.empty()) {
      RCLCPP_INFO(logger, "SDK file log enabled: %s", sdk_log_path.c_str());
    }
    auto ctx = std::make_shared<ob::Context>();
    std::vector<std::string> batch_targets = splitCsv(args.serial_number);
    if (batch_targets.empty()) {
      batch_targets.emplace_back("");
    }

    if (args.used_deprecated_upgrade_firmware) {
      RCLCPP_WARN(logger,
                  "Argument --upgrade_firmware is deprecated, please use --firmware_path instead.");
    }
    if (args.used_deprecated_preset_firmware_path) {
      RCLCPP_WARN(
          logger,
          "Argument --preset_firmware_path is deprecated, please use --preset_path instead.");
    }

    size_t success_count = 0;
    std::vector<std::string> failed_targets;
    for (size_t i = 0; i < batch_targets.size(); ++i) {
      CliArgs run_args = args;
      if (!batch_targets[i].empty()) {
        run_args.serial_number = batch_targets[i];
        run_args.usb_port.clear();
        run_args.device_ip.clear();
      }
      if (batch_targets.size() > 1) {
        RCLCPP_INFO(logger, "========== Batch %zu/%zu, target SN: %s ==========", i + 1,
                    batch_targets.size(), run_args.serial_number.c_str());
      }

      try {
        auto device = connectDevice(logger, ctx, run_args);
        auto device_info = device->getDeviceInfo();
        const auto device_identity = getDeviceIdentity(device_info);
        RCLCPP_INFO(logger, "Selected device: %s, SN: %s, UID: %s", device_info->getName(),
                    device_info->getSerialNumber(), device_info->getUid());
        if (device_identity.is_network) {
          ctx->enableNetDeviceEnumeration(true);
          RCLCPP_INFO(logger,
                      "Network device detected; reconnect will be verified by device enumeration.");
        }
        const bool enable_firmware_log = isSdkLogEnabled(run_args.sdk_log_level);
        bool firmware_log_enabled = enable_firmware_log && enableFirmwareLog(logger, device);

        if (!run_args.preset_path.empty()) {
          std::string preset_error;
          const bool preset_ok = updatePresetFirmware(logger, device, run_args.preset_path,
                                                      firmware_log_enabled, &preset_error);
          if (!preset_ok) {
            throw std::runtime_error(preset_error.empty() ? "Preset firmware update failed"
                                                          : preset_error);
          }
        }

        if (!run_args.firmware_path.empty()) {
          auto first_update =
              updateFirmware(logger, device, run_args.firmware_path, firmware_log_enabled);
          if (!first_update.success) {
            throw std::runtime_error(first_update.error_message.empty()
                                         ? "First firmware update failed"
                                         : first_update.error_message);
          }
          FirmwareUpdateResult final_update = first_update;

          if (first_update.need_reupdate) {
            RCLCPP_INFO(
                logger,
                "Firmware requires reboot and second update. Waiting for device recovery...");
            const auto second_deadline = std::chrono::steady_clock::now() +
                                         std::chrono::seconds(run_args.reconnect_timeout_sec);
            device.reset();
            device = waitForReconnectUntil(logger, ctx, run_args, device_identity, true,
                                           second_deadline, true);
            logRebootReconnectElapsed(logger, first_update, "first update recovery");
            firmware_log_enabled = enable_firmware_log && enableFirmwareLog(logger, device);
            bool second_ok = false;
            while (std::chrono::steady_clock::now() < second_deadline) {
              try {
                auto second_update =
                    updateFirmware(logger, device, run_args.firmware_path, firmware_log_enabled);
                if (!second_update.success) {
                  if (!second_update.retryable) {
                    throw std::runtime_error(second_update.error_message.empty()
                                                 ? "Second firmware update failed"
                                                 : second_update.error_message);
                  }
                  if (second_update.error_message.empty()) {
                    RCLCPP_WARN(logger, "Second firmware update attempt failed, retrying...");
                  } else {
                    RCLCPP_WARN(logger, "Second firmware update attempt failed: %s, retrying...",
                                second_update.error_message.c_str());
                  }
                  device.reset();
                  device = waitForReconnectUntil(logger, ctx, run_args, device_identity, true,
                                                 second_deadline);
                  firmware_log_enabled = enable_firmware_log && enableFirmwareLog(logger, device);
                  continue;
                }
                final_update = second_update;
                if (second_update.need_reupdate) {
                  RCLCPP_WARN(logger,
                              "Second attempt still requires reupdate, waiting and retrying...");
                  device.reset();
                  device = waitForReconnectUntil(logger, ctx, run_args, device_identity, true,
                                                 second_deadline, true);
                  logRebootReconnectElapsed(logger, second_update, "reupdate recovery");
                  firmware_log_enabled = enable_firmware_log && enableFirmwareLog(logger, device);
                  continue;
                }
                second_ok = true;
                break;
              } catch (const ob::Error &e) {
                RCLCPP_WARN(logger, "Second update transient error: %s, retrying...",
                            orbbec_camera::formatObErrorWithStatus(e).c_str());
                device.reset();
                device = waitForReconnectUntil(logger, ctx, run_args, device_identity, true,
                                               second_deadline);
                firmware_log_enabled = enable_firmware_log && enableFirmwareLog(logger, device);
              }
            }
            if (!second_ok) {
              throw std::runtime_error("Second firmware update failed after retries");
            }
          }

          RCLCPP_INFO(logger, "Waiting for device recovery after final reboot...");
          device.reset();
          device = waitForReconnect(logger, ctx, run_args, device_identity, true, true);
          logRebootReconnectElapsed(logger, final_update, "final recovery");
          device_info = device->getDeviceInfo();
          RCLCPP_INFO(logger, "Device is available after firmware update: %s, SN: %s, firmware: %s",
                      device_info->getName(), device_info->getSerialNumber(),
                      device_info->getFirmwareVersion());
        }

        success_count++;
      } catch (const ob::Error &e) {
        const std::string target =
            run_args.serial_number.empty() ? "<default>" : run_args.serial_number;
        RCLCPP_ERROR(logger, "Target %s failed: %s", target.c_str(),
                     orbbec_camera::formatObErrorWithStatus(e).c_str());
        failed_targets.push_back(target);
        if (!args.continue_on_error) {
          throw;
        }
      } catch (const std::exception &e) {
        const std::string target =
            run_args.serial_number.empty() ? "<default>" : run_args.serial_number;
        RCLCPP_ERROR(logger, "Target %s failed: %s", target.c_str(), e.what());
        failed_targets.push_back(target);
        if (!args.continue_on_error) {
          throw;
        }
      }
    }

    if (!failed_targets.empty()) {
      std::stringstream ss;
      for (size_t i = 0; i < failed_targets.size(); ++i) {
        if (i > 0) {
          ss << ", ";
        }
        ss << failed_targets[i];
      }
      RCLCPP_ERROR(logger, "Batch completed with failures. success=%zu, failed=%zu, targets=[%s]",
                   success_count, failed_targets.size(), ss.str().c_str());
      throw std::runtime_error("Batch firmware update finished with failures");
    }

    RCLCPP_INFO(logger, "Firmware tool completed successfully. Updated %zu/%zu target device(s).",
                success_count, batch_targets.size());
    rclcpp::shutdown();
    return 0;
  } catch (const ob::Error &e) {
    RCLCPP_ERROR(logger, "ob::Error: %s", orbbec_camera::formatObErrorWithStatus(e).c_str());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(logger, "Exception: %s", e.what());
  } catch (...) {
    RCLCPP_ERROR(logger, "Unknown error");
  }

  RCLCPP_ERROR(logger, "For usage and troubleshooting, see: %s", kDocumentationUrl);
  rclcpp::shutdown();
  return 1;
}
