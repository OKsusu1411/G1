#include "io.hpp"

#include "yaml_handler.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr char config_path[] = "config/g1_23dof_cfg.yaml";
constexpr std::chrono::milliseconds log_period(100);
constexpr const char* imu_columns[] = {
    "quaternion_w", "quaternion_x", "quaternion_y", "quaternion_z",
    "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
    "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
    "roll_rad", "pitch_rad", "yaw_rad", "temperature_raw",
};
constexpr const char* motor_columns[] = {
    "mode", "q_rad", "dq_rad_s", "ddq_rad_s2", "tau_est_nm",
    "temperature_casing_deg_c", "temperature_winding_deg_c", "voltage_v",
    "sensor_0", "sensor_1", "motorstate", "reserve_0", "reserve_1", "reserve_2", "reserve_3",
};
constexpr const char* button_columns[g1::gamepad_buttons] = {
    "r1", "l1", "start", "select", "r2", "l2", "f1", "f2",
    "a", "b", "x", "y", "up", "right", "down", "left",
};

// // Read a required setting and reject missing, null or blank scalar values.
// template<typename T>
// void load_setting(T& buffer, const YAML::Node& config, const char* key) {
//   const YAML::Node node = config[key];
//   const bool missing = !node.IsDefined() || node.IsNull();
//   const bool blank = !missing && node.IsScalar() &&
//                      node.Scalar().find_first_not_of(" \t\r\n") == std::string::npos;
//   if (missing || blank) {
//     throw std::runtime_error(std::string("Expected a non-empty value for ") + key);
//   }
//   try {
//     buffer = node.as<T>();
//   } catch (const YAML::BadConversion& error) {
//     throw std::runtime_error(std::string("Invalid value for ") + key + ": " + error.what());
//   }
// }

// Write and flush one complete CSV line from the application buffer.
void write_line(std::FILE* file, std::ostringstream& line) {
  line << '\n';
  if (!line) {
    throw std::runtime_error("could not format CSV line");
  }
  const std::string text = line.str();
  if (std::fwrite(text.data(), 1, text.size(), file) != text.size() || std::fflush(file) != 0) {
    throw std::runtime_error("could not write CSV line");
  }
}

// Write the named columns for one IMU.
void write_imu_header(std::ostream& row, const char* prefix) {
  for (const char* field : imu_columns) {
    row << ',' << prefix << '_' << field;
  }
}

// Write the values of one IMU in column order.
void write_imu_values(std::ostream& row, const unitree_hg::msg::dds_::IMUState_& imu) {
  for (float value : imu.quaternion()) {
    row << ',' << value;
  }
  for (float value : imu.gyroscope()) {
    row << ',' << value;
  }
  for (float value : imu.accelerometer()) {
    row << ',' << value;
  }
  for (float value : imu.rpy()) {
    row << ',' << value;
  }
  row << ',' << imu.temperature();
}

// Write the column names in the same order as the data row.
void write_header(std::FILE* file) {
  const unitree_hg::msg::dds_::LowState_ state;
  std::ostringstream header;

  // Name the sample time, LowState metadata and pelvis IMU columns.
  header << "host_sample_monotonic_ns,version_0,version_1,mode_pr,mode_machine,tick";
  write_imu_header(header, "pelvis_imu");

  // Name all SDK motor slots, then the remaining raw LowState fields.
  for (std::size_t index = 0; index < g1::motor_slots; ++index) {
    for (const char* field : motor_columns) {
      header << ",motor_" << index << '_' << field;
    }
  }
  for (std::size_t index = 0; index < state.wireless_remote().size(); ++index) {
    header << ",wireless_remote_" << index;
  }
  for (std::size_t index = 0; index < state.reserve().size(); ++index) {
    header << ",reserve_" << index;
  }
  header << ",crc";

  // Name the decoded gamepad buttons and axes.
  for (const char* button : button_columns) {
    header << ",gamepad_" << button;
  }
  header << ",gamepad_lx,gamepad_rx,gamepad_ry,gamepad_l2_axis,gamepad_ly";

  // Name the separate torso IMU receive time and data.
  header << ",torso_imu_received_monotonic_ns";
  write_imu_header(header, "torso_imu");
  write_line(file, header);
}

// Print the raw button bytes, decoded buttons and analog axes.
void print_gamepad(const g1::Io& io) {
  const auto& bytes = io.get_low_state().wireless_remote();
  const g1::GamepadData& gamepad = io.get_gamepad();

  std::printf("\n[Gamepad] \nbyte[2]=0x%02X byte[3]=0x%02X\n",
              static_cast<unsigned int>(bytes[2]),
              static_cast<unsigned int>(bytes[3]));
  for (std::size_t index = 0; index < gamepad.buttons.size(); ++index) {
    std::printf("  byte[%zu] bit[%zu] %-6s = %d\n",
                2 + index / 8, index % 8, button_columns[index],
                static_cast<int>(gamepad.buttons[index]));
  }
  std::printf("  Left stick  lx=%+.6f ly=%+.6f\n", gamepad.lx, gamepad.ly);
  std::printf("  Right stick rx=%+.6f ry=%+.6f\n", gamepad.rx, gamepad.ry);
  std::printf("  l2_axis = %+.6f\n", gamepad.l2);
  std::fflush(stdout);
}

// Write one row from the latest I/O snapshots.
void write_row(std::FILE* file, const g1::Io& io,
              std::chrono::steady_clock::time_point sample_time) {
  const unitree_hg::msg::dds_::LowState_& state = io.get_low_state();
  const g1::MotorData& motors = io.get_motors();
  const g1::GamepadData& gamepad = io.get_gamepad();
  const std::array<float, g1::motor_slots>& q = io.get_q();
  const std::array<float, g1::motor_slots>& dq = io.get_dq();
  const std::array<float, g1::motor_slots>& ddq = io.get_ddq();
  const std::array<float, g1::motor_slots>& tau_est = io.get_tau_est();
  std::ostringstream row;
  row.imbue(std::locale::classic());
  row << std::setprecision(std::numeric_limits<float>::max_digits10);

  // Record sample time and the pelvis IMU from the same LowState packet.
  row << std::chrono::duration_cast<std::chrono::nanoseconds>(
             sample_time.time_since_epoch()).count()
      << ',' << state.version()[0] << ',' << state.version()[1]
      << ',' << static_cast<unsigned int>(state.mode_pr())
      << ',' << static_cast<unsigned int>(state.mode_machine())
      << ',' << state.tick();
  write_imu_values(row, state.imu_state());

  // Write motor data in SDK slot order.
  for (std::size_t index = 0; index < g1::motor_slots; ++index) {
    row << ',' << static_cast<unsigned int>(motors.mode[index])
        << ',' << q[index] << ',' << dq[index] << ',' << ddq[index] << ',' << tau_est[index]
        << ',' << motors.temperature[index][0] << ',' << motors.temperature[index][1]
        << ',' << motors.voltage[index] << ',' << motors.sensor[index][0]
        << ',' << motors.sensor[index][1] << ',' << motors.state[index];
    for (std::uint32_t value : motors.reserve[index]) {
      row << ',' << value;
    }
  }

  // Preserve the raw remote bytes and record the decoded gamepad values.
  for (std::uint8_t value : state.wireless_remote()) {
    row << ',' << static_cast<unsigned int>(value);
  }
  for (std::uint32_t value : state.reserve()) {
    row << ',' << value;
  }
  row << ',' << state.crc();
  for (bool pressed : gamepad.buttons) {
    row << ',' << pressed;
  }
  row << ',' << gamepad.lx << ',' << gamepad.rx << ',' << gamepad.ry
      << ',' << gamepad.l2 << ',' << gamepad.ly;

  // Write the latest torso IMU, or blank fields before its first sample.
  const g1::TorsoImuData* torso_imu = io.get_torso_imu();
  if (torso_imu != nullptr) {
    row << ',' << std::chrono::duration_cast<std::chrono::nanoseconds>(
               torso_imu->received.time_since_epoch()).count();
    write_imu_values(row, torso_imu->imu);
  } else {
    row << std::string(1 + std::size(imu_columns), ',');
  }
  write_line(file, row);
}

}  // namespace

// Load the logger settings and sample new robot data at 10 Hz.
int main(int argc, char** argv) {
  if (argc != 1) {
    std::fprintf(stderr, "Usage: %s\n", argv[0]);
    return 2;
  }

  // Validate the settings before opening the CSV or starting DDS.
  std::string network;
  std::string csv_path;
  int history_buffer_size = 0;
  std::string policy_checkpoint_path;
  std::string policy_device;
  std::vector<std::string> joint_names;
  std::vector<float> natural_joint_pos;
  std::vector<float> joint_p_gain;
  std::vector<float> joint_d_gain;
  try {
    const YAML::Node config = YAML::LoadFile(config_path);
    load_setting(network, config, "network");
    load_setting(csv_path, config, "log_csv_path");
    load_setting(history_buffer_size, config, "history_buffer_size");
    load_setting(policy_checkpoint_path, config, "policy_checkpoint_path");
    load_setting(policy_device, config, "policy_device");
    load_setting(joint_names, config, "joint_names");
    load_setting(natural_joint_pos, config, "natural_joint_pos");
    load_setting(joint_p_gain, config, "joint_p_gain");
    load_setting(joint_d_gain, config, "joint_d_gain");
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s: %s\n", config_path, error.what());
    return 1;
  }

  // Create the CSV without overwriting an existing recording.
  std::FILE* file = std::fopen(csv_path.c_str(), "wx");
  if (file == nullptr) {
    std::perror(csv_path.c_str());
    return 1;
  }

  try {
    // Use the default receive-only I/O configuration.
    g1::Io io(network.c_str());
    write_header(file);

    // Keep a 100 ms schedule and skip missed cycles after a slow write.
    auto next_sample = std::chrono::steady_clock::now();
    while (true) {
      if (io.update()) {
        write_row(file, io, std::chrono::steady_clock::now());
        print_gamepad(io);
      }

      next_sample += log_period;
      const auto now = std::chrono::steady_clock::now();
      if (next_sample <= now) {
        next_sample = now + log_period;
      }
      std::this_thread::sleep_until(next_sample);
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
  }

  std::fclose(file);
  return 1;
}
