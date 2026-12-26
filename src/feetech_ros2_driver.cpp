#include <fmt/ranges.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <feetech_driver/common.hpp>
#include <feetech_driver/communication_protocol.hpp>
#include <feetech_ros2_driver/feetech_ros2_driver.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/all.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <vector>

namespace feetech_ros2_driver {
static constexpr int kMaxSpeedRaw = (1 << SMS_STS_SIGN_BIT_VELOCITY) - 1;
// why: STS SMS_STS_ACC (register 41) range is 0-254
static constexpr int kMaxAccelerationRaw = 254;
// why: preserve prior hardcoded write() defaults; STS firmware uses 0 for maximum
static constexpr int kDefaultSpeedRaw = 2400;
static constexpr int kDefaultAccelerationRaw = 50;

static feetech_driver::Expected<int> parse_optional_param(const JointParams& params,
                                                          const std::string& name,
                                                          const int default_value,
                                                          const int max_value) {
  const auto it = params.find(name);
  if (it == params.end()) {
    return default_value;
  }
  int value = 0;
  const auto& raw = it->second;
  const auto [ptr, ec] = std::from_chars(raw.data(), raw.data() + raw.size(), value);
  if (ec != std::errc{} || ptr != raw.data() + raw.size()) {
    return tl::make_unexpected(fmt::format("'{}' must be an integer, got '{}'", name, raw));
  }
  if (value < 0 || value > max_value) {
    return tl::make_unexpected(fmt::format("'{}' must be in [0, {}], got {}", name, max_value, value));
  }
  return value;
}

// why: every register configure_joints_ writes is EEPROM, and the servo
// commits it to flash before it replies. The SRAM writes in the control loop
// keep the short default reply timeout.
template <std::size_t N>
static feetech_driver::Result write_eeprom(feetech_driver::CommunicationProtocol& protocol,
                                           const uint8_t id,
                                           const uint8_t address,
                                           const std::array<uint8_t, N>& value) {
  static constexpr auto kEepromReplyTimeout = std::chrono::milliseconds(100);
  const auto previous_timeout = protocol.reply_timeout();
  protocol.set_reply_timeout(kEepromReplyTimeout);
  auto result = protocol.write(id, address, value);
  protocol.set_reply_timeout(previous_timeout);
  return result;
}

#if HARDWARE_INTERFACE_VERSION_GTE(4, 34, 0)
CallbackReturn FeetechHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
#else
CallbackReturn FeetechHardwareInterface::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
#endif
    return CallbackReturn::ERROR;
  }

  if (init_transport_() != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  JointIdConfigMap yaml_by_id;
  if (load_yaml_config_and_warn_(yaml_by_id) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (configure_joints_(yaml_by_id) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (validate_model_series_() != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn FeetechHardwareInterface::init_transport_() {
  const auto usb_port_it = info_.hardware_parameters.find("usb_port");
  if (usb_port_it == info_.hardware_parameters.end()) {
    spdlog::error(
        "FeetechHardwareInterface::init_transport_ Hardware parameter [usb_port] not found! "
        "Make sure to have <param name=\"usb_port\">/dev/XXXX</param>");
    return CallbackReturn::ERROR;
  }

  auto serial_port = std::make_unique<feetech_driver::SerialPort>(usb_port_it->second);

  if (const auto result = serial_port->configure(); !result) {
    spdlog::error("FeetechHardwareInterface::init_transport_ -> {}", result.error());
    return CallbackReturn::ERROR;
  }

  communication_protocol_ = std::make_unique<feetech_driver::CommunicationProtocol>(std::move(serial_port));

  return CallbackReturn::SUCCESS;
}

// Optional YAML overlay — if not provided, URDF params are used as-is.
// Builds an ID-keyed map: URDF id is the hardware identity, YAML name is just a label.
CallbackReturn FeetechHardwareInterface::load_yaml_config_and_warn_(JointIdConfigMap& out_yaml) {
  out_yaml.clear();

  const auto cfg_it = info_.hardware_parameters.find("joint_config_file");
  if (cfg_it == info_.hardware_parameters.end() || cfg_it->second.empty()) {
    return CallbackReturn::SUCCESS;  // no YAML — fall back to URDF params only
  }

  auto loaded = load_joint_config(cfg_it->second);
  if (!loaded) {
    return CallbackReturn::ERROR;
  }

  // Re-key by servo id
  for (auto& [name, params] : *loaded) {
    auto it = params.find("id");
    if (it == params.end()) {
      spdlog::error("YAML joint '{}' has no 'id' parameter", name);
      return CallbackReturn::ERROR;
    }
    int id = std::stoi(it->second);
    if (!out_yaml.emplace(id, std::move(params)).second) {
      spdlog::error("Duplicate servo id {} in YAML (joint '{}')", id, name);
      return CallbackReturn::ERROR;
    }
  }

  // Warn: URDF ids missing in YAML
  for (const auto& j : info_.joints) {
    auto id_it = j.parameters.find("id");
    if (id_it != j.parameters.end() && out_yaml.find(std::stoi(id_it->second)) == out_yaml.end()) {
      spdlog::warn("URDF joint '{}' (id={}) has no YAML entry (using URDF defaults)", j.name, id_it->second);
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn FeetechHardwareInterface::configure_joints_(const JointIdConfigMap& yaml_by_id) {
  joint_ids_.assign(info_.joints.size(), 0);
  joint_speeds_raw_.assign(info_.joints.size(), kDefaultSpeedRaw);
  joint_accelerations_raw_.assign(info_.joints.size(), kDefaultAccelerationRaw);

  // why: validate all joints before bus IO so bad config never mutates earlier servos
  std::vector<JointParams> all_merged_params;
  all_merged_params.reserve(info_.joints.size());

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto& joint = info_.joints[i];
    const std::string& joint_name = joint.name;

    // Required: id (from URDF — hardware identity)
    const auto urdf_id_it = joint.parameters.find("id");
    if (urdf_id_it == joint.parameters.end()) {
      spdlog::error("Joint '{}' does not have required 'id' parameter", joint_name);
      return CallbackReturn::ERROR;
    }
    const int id = std::stoi(urdf_id_it->second);
    joint_ids_[i] = static_cast<uint8_t>(id);

    // Merge YAML config (looked up by servo id) over URDF params
    JointParams merged_params;
    if (auto it = yaml_by_id.find(id); it != yaml_by_id.end()) {
      merged_params = merge_joint_params(it->second, joint.parameters);
    } else {
      merged_params = JointParams(joint.parameters.begin(), joint.parameters.end());
    }

    if (merged_params.find("offset") != merged_params.end()) {
      spdlog::warn("Joint '{}': 'offset' param is deprecated and ignored — use 'homing_offset' instead", joint_name);
    }

    const auto speed = parse_optional_param(merged_params, "speed", kDefaultSpeedRaw, kMaxSpeedRaw);
    if (!speed) {
      spdlog::error("Joint '{}': {}", joint_name, speed.error());
      return CallbackReturn::ERROR;
    }
    const auto acceleration =
        parse_optional_param(merged_params, "acceleration", kDefaultAccelerationRaw, kMaxAccelerationRaw);
    if (!acceleration) {
      spdlog::error("Joint '{}': {}", joint_name, acceleration.error());
      return CallbackReturn::ERROR;
    }

    joint_speeds_raw_[i] = *speed;
    joint_accelerations_raw_[i] = *acceleration;
    all_merged_params.push_back(std::move(merged_params));
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto& merged_params = all_merged_params[i];
    const auto id = joint_ids_[i];

    // Read each EEPROM setting first and write it only when the servo holds a
    // different value. A restart with nothing to change touches neither the
    // torque nor the EEPROM lock. Torque is not enabled here: it follows the
    // lifecycle (off at configure, on at activate for commanded joints).
    bool eeprom_unlocked = false;
    const auto apply_eeprom =
        [&](const std::string_view parameter_name, const uint8_t address, const auto& desired) -> bool {
      std::remove_cvref_t<decltype(desired)> current{};
      if (const auto read_result = communication_protocol_->read(id, address, &current);
          read_result && current == desired) {
        return true;
      }
      // Disable torque and unlock EPROM before the first parameter write
      if (!eeprom_unlocked) {
        if (const auto result = communication_protocol_->disable_torque(id); !result) {
          spdlog::error("FeetechHardwareInterface::configure_joints_ disable_torque -> {}", result.error());
          return false;
        }
        eeprom_unlocked = true;
      }
      if (const auto result = write_eeprom(*communication_protocol_, id, address, desired); !result) {
        spdlog::error("FeetechHardwareInterface::configure_joints_ [{}] -> {}", parameter_name, result.error());
        return false;
      }
      return true;
    };

    // Single-byte parameters (0-255)
    for (const auto& [parameter_name, address] : {std::pair{"p_coefficient", SMS_STS_P_COEF},
                                                  {"d_coefficient", SMS_STS_D_COEF},
                                                  {"i_coefficient", SMS_STS_I_COEF},
                                                  {"overload_torque", SMS_STS_OVERLOAD_TORQUE},
                                                  {"return_delay_time", SMS_STS_RETURN_DELAY}}) {
      if (const auto param_it = merged_params.find(parameter_name); param_it != merged_params.end()) {
        if (!apply_eeprom(parameter_name,
                          address,
                          std::experimental::make_array(static_cast<uint8_t>(std::stoi(param_it->second))))) {
          return CallbackReturn::ERROR;
        }
      }
    }

    // Two-byte unsigned parameters
    for (const auto& [parameter_name, address] : {std::pair{"range_min", SMS_STS_MIN_ANGLE_LIMIT_L},
                                                  {"range_max", SMS_STS_MAX_ANGLE_LIMIT_L},
                                                  {"max_torque_limit", SMS_STS_MAX_TORQUE_L},
                                                  {"protection_current", SMS_STS_PROTECTION_CURRENT_L}}) {
      if (const auto param_it = merged_params.find(parameter_name); param_it != merged_params.end()) {
        std::array<uint8_t, 2> buf{};
        feetech_driver::to_sts(&buf[0], &buf[1], std::stoi(param_it->second));
        if (!apply_eeprom(parameter_name, address, buf)) {
          return CallbackReturn::ERROR;
        }
      }
    }

    // Two-byte signed parameters (sign-magnitude encoding)
    for (const auto& [parameter_name, address, sign_bit] :
         {std::tuple{"homing_offset", SMS_STS_OFS_L, SMS_STS_SIGN_BIT_HOMING_OFFSET}}) {
      if (const auto param_it = merged_params.find(parameter_name); param_it != merged_params.end()) {
        std::array<uint8_t, 2> buf{};
        const int value = feetech_driver::encode_sign_magnitude(std::stoi(param_it->second), sign_bit);
        feetech_driver::to_sts(&buf[0], &buf[1], value);
        if (!apply_eeprom(parameter_name, address, buf)) {
          return CallbackReturn::ERROR;
        }
      }
    }

    // Lock EPROM after writing parameters
    if (eeprom_unlocked) {
      if (const auto result = communication_protocol_->lock_eprom(id); !result) {
        spdlog::error("FeetechHardwareInterface::configure_joints_ lock_eprom -> {}", result.error());
        return CallbackReturn::ERROR;
      }
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn FeetechHardwareInterface::validate_model_series_() {
  const auto joint_model_series = joint_ids_ | ranges::views::transform([&](const auto id) {
                                    return communication_protocol_->read_model_number(id)
                                        .and_then(feetech_driver::get_model_name)
                                        .and_then(feetech_driver::get_model_series);
                                  });

  if (std::ranges::any_of(joint_model_series, [](const auto& series) { return !series.has_value(); })) {
    spdlog::error("FeetechHardware::validate_model_series_ [One of the joints has an error]. Input: {}",
                  ranges::views::zip(joint_ids_, joint_model_series));
    return CallbackReturn::ERROR;
  }

  const auto js = joint_model_series | ranges::views::transform([](const auto& series) { return series.value(); });

  if (ranges::any_of(js, [](const auto& series) { return series != feetech_driver::ModelSeries::kSts; })) {
    spdlog::error("FeetechHardware::validate_model_series_ [Only STS series is supported]. Input (id, series): {}",
                  ranges::views::zip(joint_ids_, js));
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> FeetechHardwareInterface::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_hw_positions_.resize(info_.joints.size(), 0.0);
  state_hw_velocities_.resize(info_.joints.size(), 0.0);
  for (uint i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &state_hw_positions_[i]);
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &state_hw_velocities_[i]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> FeetechHardwareInterface::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  hw_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  for (uint i = 0; i < info_.joints.size(); i++) {
    if (!info_.joints[i].command_interfaces.empty()) {
      command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    }
  }

  return command_interfaces;
}

hardware_interface::return_type FeetechHardwareInterface::read(const rclcpp::Time& /* time */,
                                                               const rclcpp::Duration& /* period */) {
  // 4 = 2 bytes for position + 2 bytes for speed
  std::vector<std::array<uint8_t, 4>> data;
  data.reserve(joint_ids_.size());
  if (auto result = communication_protocol_->sync_read(joint_ids_, SMS_STS_PRESENT_POSITION_L, &data); !result) {
    spdlog::error("FeetechHardwareInterface::read -> {}", result.error());
    return hardware_interface::return_type::ERROR;
  }
  ranges::for_each(data | ranges::views::enumerate, [&](const auto& values) {
    const auto& [index, readings] = values;
    state_hw_positions_[index] = feetech_driver::to_radians(
        feetech_driver::from_sts(feetech_driver::WordBytes{.low = readings[0], .high = readings[1]}) -
        feetech_driver::kStsMidpoint);
    state_hw_velocities_[index] = feetech_driver::to_radians(
        feetech_driver::from_sts(feetech_driver::WordBytes{.low = readings[2], .high = readings[3]}));
  });
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type FeetechHardwareInterface::write(const rclcpp::Time& /* time */,
                                                                const rclcpp::Duration& /* period */) {
  // Create vectors only for joints that have command interfaces
  std::vector<uint8_t> commanded_joint_ids;
  std::vector<int> commanded_positions;
  std::vector<int> commanded_speeds;
  std::vector<int> commanded_accelerations;

  for (uint i = 0; i < info_.joints.size(); i++) {
    // Only include joints with command interfaces
    if (!info_.joints[i].command_interfaces.empty()) {
      commanded_joint_ids.push_back(joint_ids_[i]);
      commanded_positions.push_back(feetech_driver::from_radians(hw_positions_[i]) + feetech_driver::kStsMidpoint);
      commanded_speeds.push_back(joint_speeds_raw_[i]);
      commanded_accelerations.push_back(joint_accelerations_raw_[i]);
    }
  }

  // Only send commands if there are joints to command
  if (!commanded_joint_ids.empty()) {
    const auto write_result = communication_protocol_->sync_write_position(
        commanded_joint_ids, commanded_positions, commanded_speeds, commanded_accelerations);
    if (!write_result) {
      spdlog::error("FeetechHardwareInterface::write -> {}", write_result.error());
      return hardware_interface::return_type::ERROR;
    }
  }

  return hardware_interface::return_type::OK;
}

// Torque follows the lifecycle: off at configure, on at activate, off at
// deactivate. Joints without a command interface stay off at activate, the
// same rule write() applies, so a state-only arm (a leader arm) stays limp.
CallbackReturn FeetechHardwareInterface::set_torque(const std::vector<uint8_t>& ids,
                                                    const bool enable,
                                                    const std::string_view caller) {
  // One write per servo rather than a broadcast sync_write: each write is
  // acknowledged with a status packet, so a servo that missed the command or
  // reports a fault fails the transition instead of being silently skipped.
  // Every servo is still attempted, so a torque-off pass reaches the rest of
  // the bus even when one servo does not answer.
  auto status = CallbackReturn::SUCCESS;
  for (const auto id : ids) {
    const auto result = communication_protocol_->set_torque(id, enable);
    if (result) {
      continue;
    }
    // why: a servo in overload protection acknowledges every write with a
    // fault flag. Count that as done for torque-off so deactivate does not fail
    // until the servo cools. Torque-on still fails on a fault, and a missing or
    // malformed reply always fails.
    if (!enable && result.error().is_fault) {
      spdlog::warn("FeetechHardwareInterface::{} [id={}] -> {}", caller, id, result.error().message);
      continue;
    }
    spdlog::error("FeetechHardwareInterface::{} [id={}] -> {}", caller, id, result.error().message);
    status = CallbackReturn::ERROR;
  }
  return status;
}

CallbackReturn FeetechHardwareInterface::on_configure(const rclcpp_lifecycle::State& /* previous_state */) {
  // all joints torque off until on_activate
  return set_torque(joint_ids_, false, "on_configure");
}

CallbackReturn FeetechHardwareInterface::on_activate(const rclcpp_lifecycle::State& /* previous_state */) {
  // Time/Duration are not used. A failed read leaves state_hw_positions_ at
  // its zero-initialised value; seeding the command from that and enabling
  // torque would send tick 2048 to every servo on the first write(), so abort
  // the activation instead.
  if (read(rclcpp::Time{}, rclcpp::Duration::from_seconds(0)) != hardware_interface::return_type::OK) {
    spdlog::error("FeetechHardwareInterface::on_activate -> initial read failed, torque left off");
    return CallbackReturn::ERROR;
  }
  // Set the initial command to current joint positions
  hw_positions_ = state_hw_positions_;
  // torque on for the commanded joints only, after the command is seeded so
  // the first write() holds the pose the arm is already in
  std::vector<uint8_t> commanded_joint_ids;
  for (uint i = 0; i < info_.joints.size(); i++) {
    if (!info_.joints[i].command_interfaces.empty()) {
      commanded_joint_ids.push_back(joint_ids_[i]);
    }
  }
  if (set_torque(commanded_joint_ids, true, "on_activate") != CallbackReturn::SUCCESS) {
    // set_torque attempts every servo, so some may now hold torque. ros2_control
    // does not call on_deactivate after a failed activation; undo it here so a
    // failed activation leaves the arm limp, the same as before it started.
    std::ignore = set_torque(commanded_joint_ids, false, "on_activate");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn FeetechHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& /* previous_state */) {
  // all joints torque off
  return set_torque(joint_ids_, false, "on_deactivate");
}

}  // namespace feetech_ros2_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(feetech_ros2_driver::FeetechHardwareInterface, hardware_interface::SystemInterface)
