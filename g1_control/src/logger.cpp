#include "io.hpp"

#include <yaml-cpp/yaml.h>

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

namespace {

constexpr char kConfigPath[] = "config/g1_23dof_cfg.yaml";
constexpr std::chrono::milliseconds kLogPeriod(100);
constexpr const char* kImuColumns[] = {
    "quaternion_w", "quaternion_x", "quaternion_y", "quaternion_z",
    "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
    "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
    "roll_rad", "pitch_rad", "yaw_rad", "temperature_raw",
};
constexpr const char* kMotorColumns[] = {
    "mode", "q_rad", "dq_rad_s", "ddq_rad_s2", "tau_est_nm",
    "temperature_casing_deg_c", "temperature_winding_deg_c", "voltage_v",
    "sensor_0", "sensor_1", "motorstate", "reserve_0", "reserve_1", "reserve_2", "reserve_3",
};
constexpr const char* kButtonColumns[g1::kGamepadButtons] = {
    "r1", "l1", "start", "select", "r2", "l2", "f1", "f2",
    "a", "b", "x", "y", "up", "right", "down", "left",
};

// Read a required non-blank scalar from the logger configuration.
template<typename T>
std::string load_setting(T& buffer, const YAML::Node& config, const char* key) {
  const YAML::Node node = config[key];
  const std::string value = node.as<std::string>();
}

// Write and flush one complete CSV line from the application buffer.
void WriteLine(std::FILE* file, std::ostringstream& line) {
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
void WriteImuHeader(std::ostream& row, const char* prefix) {
  for (const char* field : kImuColumns) {
    row << ',' << prefix << '_' << field;
  }
}

// Write the values of one IMU in column order.
void WriteImuValues(std::ostream& row, const unitree_hg::msg::dds_::IMUState_& imu) {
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
void WriteHeader(std::FILE* file) {
  const unitree_hg::msg::dds_::LowState_ state;
  std::ostringstream header;

  // Name the sample time, LowState metadata and pelvis IMU columns.
  header << "host_sample_monotonic_ns,version_0,version_1,mode_pr,mode_machine,tick";
  WriteImuHeader(header, "pelvis_imu");

  // Name all SDK motor slots, then the remaining raw LowState fields.
  for (std::size_t index = 0; index < g1::kMotorSlots; ++index) {
    for (const char* field : kMotorColumns) {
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
  for (const char* button : kButtonColumns) {
    header << ",gamepad_" << button;
  }
  header << ",gamepad_lx,gamepad_rx,gamepad_ry,gamepad_l2_axis,gamepad_ly";

  // Name the separate torso IMU receive time and data.
  header << ",torso_imu_received_monotonic_ns";
  WriteImuHeader(header, "torso_imu");
  WriteLine(file, header);
}

// Write one row from the latest I/O snapshots.
void WriteRow(std::FILE* file, const g1::Io& io,
              std::chrono::steady_clock::time_point sample_time) {
  const unitree_hg::msg::dds_::LowState_& state = io.GetLowState();
  const g1::MotorData& motors = io.GetMotors();
  const g1::GamepadData& gamepad = io.GetGamepad();
  const std::array<float, g1::kMotorSlots>& q = io.GetQ();
  const std::array<float, g1::kMotorSlots>& dq = io.GetDq();
  const std::array<float, g1::kMotorSlots>& ddq = io.GetDdq();
  const std::array<float, g1::kMotorSlots>& tau_est = io.GetTauEst();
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
  WriteImuValues(row, state.imu_state());

  // Write motor data in SDK slot order.
  for (std::size_t index = 0; index < g1::kMotorSlots; ++index) {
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
  const g1::TorsoImuData* torso_imu = io.GetTorsoImu();
  if (torso_imu != nullptr) {
    row << ',' << std::chrono::duration_cast<std::chrono::nanoseconds>(
               torso_imu->received.time_since_epoch()).count();
    WriteImuValues(row, torso_imu->imu);
  } else {
    row << std::string(1 + std::size(kImuColumns), ',');
  }
  WriteLine(file, row);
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
  try {
    const YAML::Node config = YAML::LoadFile(kConfigPath);
    ReadSetting(&network,config, "network");
    ReadSetting(&csv_path, config, "log_csv_path");

  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s: %s\n", kConfigPath, error.what());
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
    WriteHeader(file);

    // Keep a 100 ms schedule and skip missed cycles after a slow write.
    auto next_sample = std::chrono::steady_clock::now();
    while (true) {
      if (io.Update()) {
        WriteRow(file, io, std::chrono::steady_clock::now());
      }

      next_sample += kLogPeriod;
      const auto now = std::chrono::steady_clock::now();
      if (next_sample <= now) {
        next_sample = now + kLogPeriod;
      }
      std::this_thread::sleep_until(next_sample);
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
  }

  std::fclose(file);
  return 1;
}
