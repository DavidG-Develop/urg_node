/*
 * Copyright (c) 2013, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Author: Chad Rockey
 */

#ifndef URG_NODE__URG_C_WRAPPER_HPP_
#define URG_NODE__URG_C_WRAPPER_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/multi_echo_laser_scan.hpp"

namespace urg_node
{
struct URGStatus
{
  uint16_t status{0}, operating_mode{0}, area_number{0};
  bool error_status{false};
  uint16_t error_code{0};
  bool lockout_status{false};
};
struct UrgDetectionReport
{
  uint16_t status{0}, area{0}, distance{0};
  float angle{0};
};
struct EthernetConnection {std::string ip_address; int ip_port;};
struct SerialConnection {std::string serial_port; int serial_baud;};

struct IOOptions
{
  int connection_timeout_ms{2000};
  int read_timeout_ms{1000};
  std::function<bool()> cancelled;
  rclcpp::Clock::SharedPtr clock;
};

enum class ErrorCategory {None, Checksum, Protocol, Timeout, Connection, Configuration,
  Sensor, Unsupported, Internal};
enum class MeasurementState {Unknown, Stopped, Active};
struct ScanResult
{
  bool success{false};
  int error_code{0};
  std::string operation;
  int transport_errno{0};
  std::string description;
  std::string sensor_status;
  ErrorCategory category{ErrorCategory::None};
  bool connection_usable{false};
  MeasurementState measurement{MeasurementState::Unknown};
  bool protocol_synchronized{false};
  bool recovery_required{false};
  bool reconnect_required{false};
  int beams{0};
  std::chrono::nanoseconds duration{0};
};

class DeviceError : public std::runtime_error
{
public:
  explicit DeviceError(ScanResult result)
  : std::runtime_error(result.description), result_(std::move(result)) {}
  const ScanResult & result() const {return result_;}

private:
  ScanResult result_;
};

// Not internally concurrent. One owner must serialize all calls, including destruction.
class URGCWrapper
{
public:
  URGCWrapper(
    const EthernetConnection & connection, bool & using_intensity,
    bool & using_multiecho, const rclcpp::Logger & logger = rclcpp::get_logger("urg_c_wrapper"),
    bool debug_connection = false, IOOptions options = IOOptions());
  URGCWrapper(
    const SerialConnection & connection, bool & using_intensity,
    bool & using_multiecho, const rclcpp::Logger & logger = rclcpp::get_logger("urg_c_wrapper"),
    bool debug_connection = false, IOOptions options = IOOptions());
  ~URGCWrapper() noexcept;
  URGCWrapper(const URGCWrapper &) = delete;
  URGCWrapper & operator=(const URGCWrapper &) = delete;

  void start();
  void stop();
  void close() noexcept;
  bool recover();  // bounded QT synchronization; leaves measurement stopped
  bool isStarted() const;
  bool canQuery() const {return synchronized_ && !started_;}
  bool refreshStatus();  // only legal when stopped and synchronized
  ScanResult acquireScan(sensor_msgs::msg::LaserScan & msg);
  ScanResult acquireScan(sensor_msgs::msg::MultiEchoLaserScan & msg);
  bool grabScan(sensor_msgs::msg::LaserScan & msg) {return acquireScan(msg).success;}
  bool grabScan(sensor_msgs::msg::MultiEchoLaserScan & msg) {return acquireScan(msg).success;}
  const ScanResult & lastResult() const {return last_result_;}

  double getRangeMin() const;
  double getRangeMax() const;
  double getAngleMin() const;
  double getAngleMax() const;
  double getAngleMinLimit() const;
  double getAngleMaxLimit() const;
  double getAngleIncrement() const;
  double getScanPeriod() const;
  double getTimeIncrement() const;
  std::string getIPAddress() const {return ip_address_;}
  int getIPPort() const {return ip_port_;}
  std::string getSerialPort() const {return serial_port_;}
  int getSerialBaud() const {return serial_baud_;}
  std::string getVendorName();
  std::string getProductName();
  std::string getFirmwareVersion();
  std::string getFirmwareDate();
  std::string getProtocolVersion();
  std::string getDeviceID();
  std::string getSensorStatus();  // cached, never issues commands
  std::string getSensorState();  // cached
  rclcpp::Duration getComputedLatency() const {return system_latency_;}
  rclcpp::Duration getUserLatency() const {return user_latency_;}
  void setFrameId(const std::string & frame_id) {frame_id_ = frame_id;}
  void setUserLatency(double latency);
  bool setAngleLimitsAndCluster(double & angle_min, double & angle_max, int cluster);
  void setSkip(int skip);
  rclcpp::Duration computeLatency(size_t num_measurements);
  bool getAR00Status(URGStatus & status);
  bool getDL00Status(UrgDetectionReport & report);

private:
  struct Device;
  std::unique_ptr<Device> device_;
  [[noreturn]] void fail(const std::string & operation, int code);
  void open(bool intensity, bool multiecho);
  void initialize(bool intensity, bool multiecho);
  ScanResult read();
  rclcpp::Time scanStamp() const;
  rclcpp::Duration getAngularTimeOffset() const;
  rclcpp::Duration getNativeClockOffset(size_t count);
  rclcpp::Duration getTimeStampOffset(size_t count);
  std::string sendCommand(const std::string & command);
  bool validateStatusFrame(
    const std::string & response, const std::string & command,
    size_t minimum_size, std::string & body) const;

  std::string ip_address_, serial_port_, frame_id_;
  int ip_port_{0}, serial_baud_{0};
  int first_step_{0}, last_step_{0}, cluster_{1}, skip_{0};
  bool use_intensity_{false}, use_multiecho_{false}, started_{false}, synchronized_{false};
  bool received_scan_{false};
  int measurement_type_{0};
  int64_t scan_stamp_ns_{0};
  int64_t sensor_elapsed_ns_{0}, first_header_steady_ns_{0};
  long previous_sensor_stamp_{-1};  // NOLINT(runtime/int)
  rclcpp::Duration system_latency_{std::chrono::seconds(0)};
  rclcpp::Duration user_latency_{std::chrono::seconds(0)};
  std::string vendor_, product_, firmware_, firmware_date_, protocol_, id_, status_, state_;
  ScanResult last_result_;
  rclcpp::Logger logger_;
  bool debug_connection_;
  IOOptions options_;
};
}  // namespace urg_node
#endif  // URG_NODE__URG_C_WRAPPER_HPP_
