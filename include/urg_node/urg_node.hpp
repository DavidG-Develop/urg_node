/*
 * Copyright (c) 2013, Willow Garage, Inc.
 * Copyright (c) 2017, Clearpath Robotics, Inc.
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
 * Author: Mike O'Driscoll
 */

#ifndef URG_NODE__URG_NODE_HPP_
#define URG_NODE__URG_NODE_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "laser_proc/laser_publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "urg_node_msgs/msg/status.hpp"
#include "urg_node/urg_c_wrapper.hpp"

namespace urg_node
{
enum class ConnectionState
{
  Disconnected, Connecting, Connected, Configuring, Calibrating,
  Starting, Streaming, Recovering, Backoff, Stopping
};
const char * stateName(ConnectionState state);

struct DriverSnapshot
{
  ConnectionState state{ConnectionState::Disconnected};
  bool measurement_started{false};
  MeasurementState measurement{MeasurementState::Stopped};
  std::string vendor, product, firmware, firmware_date, protocol, device_id, device_status;
  uint16_t sensor_error{0};
  bool lockout{false};
  ScanResult last_error;
  std::string last_operation;
  uint64_t scans{0}, consecutive_errors{0}, scan_errors{0}, checksum_errors{0};
  uint64_t protocol_errors{0}, timeouts{0}, connection_failures{0};
  uint64_t recovery_attempts{0}, successful_recoveries{0};
  uint64_t reconnect_attempts{0}, successful_reconnects{0};
  double expected_frequency{0}, actual_frequency{0}, system_latency{0}, user_latency{0};
  int reconnect_backoff_ms{0};
  double angle_min_limit{0}, angle_max_limit{0}, step_angle{0};
  std::chrono::steady_clock::time_point last_valid_scan{};
};

class UrgNode : public rclcpp::Node
{
public:
  explicit UrgNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~UrgNode() override;
  void shutdown();  // Interrupt I/O and join once; also called by the destructor.
  void run();  // Idempotent; constructor starts the worker.
  void initSetup();  // Idempotent compatibility entry point.
  bool updateStatus();  // Bounded synchronous compatibility API; ROS service is deferred.
  DriverSnapshot snapshot() const;

private:
  struct Config
  {
    std::string ip_address, serial_port{"/dev/cu.usbmodem141101"}, frame{"laser"};
    int ip_port{10940}, serial_baud{115200}, error_limit{4}, cluster{1}, skip{0};
    bool calibrate{false}, intensity{false}, multiecho{false}, detailed{false}, debug{false};
    double angle_min{-3.14}, angle_max{3.14}, latency{0}, tolerance{0.05}, window{5};
    int connect_timeout{2000}, read_timeout{1000}, initial_delay{500}, max_delay{30000};
    double multiplier{2.0}, jitter{0.2};
    int max_recoveries{2}, watchdog{1000}, stable_time{10000}, log_throttle{2000};
  };
  using StatusCompletion = std::function<void(bool, const std::string &)>;
  Config config() const;
  static void applyParameters(Config & config, const std::vector<rclcpp::Parameter> & parameters);
  static std::string validate(const Config & config);
  rcl_interfaces::msg::SetParametersResult validateParameters(
    const std::vector<rclcpp::Parameter> & parameters);
  void commitParameters(const std::vector<rclcpp::Parameter> & parameters);
  bool enqueueStatus(StatusCompletion completion);
  void finishStatus(bool success, const std::string & reason);
  void queryStatus(URGCWrapper & device, const Config & config);
  void configure(URGCWrapper & device, const Config & config);
  void worker() noexcept;
  void setState(ConnectionState state);
  bool stopping();
  void populateFrequencyStatus(diagnostic_updater::DiagnosticStatusWrapper & status);
  void populateDiagnosticsStatus(diagnostic_updater::DiagnosticStatusWrapper & status);

  // All shared config, status requests and diagnostics are protected by this mutex.
  // It is never held across device I/O, ROS publication, sleeps or thread joins.
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  Config config_;
  DriverSnapshot snapshot_;
  StatusCompletion status_request_;
  bool status_in_progress_{false};
  std::atomic_bool stop_{false};
  std::mutex lifecycle_mutex_;
  std::thread worker_;
  std::once_flag setup_once_, run_once_;
  const std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
  diagnostic_updater::Updater diagnostic_updater_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;
  std::unique_ptr<laser_proc::LaserPublisher> echoes_pub_;
  rclcpp::Publisher<urg_node_msgs::msg::Status>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr status_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_parameters_callback_;
};
}  // namespace urg_node
#endif  // URG_NODE__URG_NODE_HPP_
