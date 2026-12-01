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
 * Author: Chad Rockey, Michael Carroll, Mike O'Driscoll
 */

#include "urg_node/urg_node.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <future>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>

namespace urg_node
{
using Steady = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;

const char * stateName(ConnectionState state)
{
  switch (state) {
    case ConnectionState::Disconnected: return "DISCONNECTED";
    case ConnectionState::Connecting: return "CONNECTING";
    case ConnectionState::Connected: return "CONNECTED";
    case ConnectionState::Configuring: return "CONFIGURING";
    case ConnectionState::Calibrating: return "CALIBRATING";
    case ConnectionState::Starting: return "STARTING";
    case ConnectionState::Streaming: return "STREAMING";
    case ConnectionState::Recovering: return "RECOVERING";
    case ConnectionState::Backoff: return "BACKOFF";
    case ConnectionState::Stopping: return "STOPPING";
  }
  return "UNKNOWN";
}

UrgNode::UrgNode(const rclcpp::NodeOptions & options)
: Node("urg_node", options), diagnostic_updater_(
    this, 1.0, diagnostic_msgs::msg::DiagnosticStatus::ERROR)
{
  initSetup();
  run();  // Last potentially throwing constructor operation.
}

void UrgNode::initSetup()
{
  std::call_once(setup_once_, [this] {
      rcl_interfaces::msg::ParameterDescriptor fixed;
      fixed.read_only = true;
      auto integer = [this](const std::string & name, int value,
      const rcl_interfaces::msg::ParameterDescriptor & descriptor =
      rcl_interfaces::msg::ParameterDescriptor()) {
        const auto result = declare_parameter<int64_t>(name, value, descriptor);
        if (result < std::numeric_limits<int>::min() || result > std::numeric_limits<int>::max()) {
          throw std::invalid_argument(name + " overflows a driver integer");
        }
        return static_cast<int>(result);
      };
      config_.ip_address = declare_parameter<std::string>("ip_address", "", fixed);
      config_.ip_port = integer("ip_port", config_.ip_port, fixed);
      config_.serial_port = declare_parameter<std::string>("serial_port", config_.serial_port,
        fixed);
      config_.serial_baud = integer("serial_baud", config_.serial_baud, fixed);
      config_.calibrate = declare_parameter<bool>("calibrate_time", config_.calibrate, fixed);
      config_.intensity = declare_parameter<bool>("publish_intensity", config_.intensity, fixed);
      config_.multiecho = declare_parameter<bool>("publish_multiecho", config_.multiecho, fixed);
      config_.detailed = declare_parameter<bool>("get_detailed_status", config_.detailed, fixed);
      config_.debug = declare_parameter<bool>("debug_connection", config_.debug, fixed);
      config_.tolerance = declare_parameter<double>("diagnostics_tolerance", config_.tolerance,
        fixed);
      config_.window = declare_parameter<double>("diagnostics_window_time", config_.window, fixed);
      config_.connect_timeout = integer("connection_timeout_ms",
        config_.connect_timeout, fixed);
      config_.read_timeout = integer("read_timeout_ms", config_.read_timeout, fixed);
      config_.initial_delay = integer("reconnect_initial_delay_ms",
        config_.initial_delay, fixed);
      config_.max_delay = integer("reconnect_max_delay_ms", config_.max_delay,
        fixed);
      config_.multiplier = declare_parameter<double>("reconnect_backoff_multiplier",
        config_.multiplier, fixed);
      config_.jitter = declare_parameter<double>("reconnect_jitter", config_.jitter, fixed);
      config_.max_recoveries = integer("max_recovery_attempts",
        config_.max_recoveries, fixed);
      config_.watchdog = integer("scan_watchdog_timeout_ms", config_.watchdog,
        fixed);
      config_.stable_time = integer("reconnect_stable_time_ms", config_.stable_time,
        fixed);
      config_.log_throttle = integer("log_throttle_ms", config_.log_throttle, fixed);
      config_.frame = declare_parameter<std::string>("laser_frame_id", config_.frame);
      config_.error_limit = integer("error_limit", config_.error_limit);
      config_.latency = declare_parameter<double>("default_user_latency", config_.latency);
      config_.angle_min = declare_parameter<double>("angle_min", config_.angle_min);
      config_.angle_max = declare_parameter<double>("angle_max", config_.angle_max);
      config_.cluster = integer("cluster", config_.cluster);
      config_.skip = integer("skip", config_.skip);
      const auto invalid = validate(config_);
      if (!invalid.empty()) {throw std::invalid_argument(invalid);}
      if (config_.multiecho) {
        echoes_pub_ = std::make_unique<laser_proc::LaserPublisher>(get_node_topics_interface(), 20);
      } else {
        laser_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 20);
      }
    // Existing publisher was described as latched, but did not use durable QoS.
      rclcpp::PublisherOptions status_options;
      status_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      status_pub_ = create_publisher<urg_node_msgs::msg::Status>(
      "laser_status", rclcpp::QoS(1).transient_local(), status_options);
      using Service = rclcpp::Service<std_srvs::srv::Trigger>;
      status_service_ = create_service<std_srvs::srv::Trigger>("update_laser_status",
      [this](Service::SharedPtr service, std::shared_ptr<rmw_request_id_t> header,
      std_srvs::srv::Trigger::Request::SharedPtr) {
        const std::weak_ptr<Service> weak = service;
        auto complete = [weak, header](bool success, const std::string & message) {
          if (auto handle = weak.lock()) {
            std_srvs::srv::Trigger::Response response;
            response.success = success;
            response.message = message;
            try {
              handle->send_response(*header, response);
            } catch (const std::exception &) {
            }
          }
        };
        if (!enqueueStatus(complete)) {
          complete(false, "Sensor not streaming, stopping, or a status request is already pending");
        }
      });
      diagnostic_updater_.setHardwareID("not connected");
      // Jazzy's updater prefixes only the node basename. Qualify tasks so two
      // namespaced components cannot overwrite each other's aggregated health.
      const std::string diagnostic_prefix = std::string(get_namespace()) == "/" ? "" :
      std::string(get_namespace()) + "/";
      diagnostic_updater_.add(diagnostic_prefix + "Hardware Status", this,
      &UrgNode::populateDiagnosticsStatus);
      diagnostic_updater_.add(diagnostic_prefix +
      (config_.multiecho ? "Laser Echoes" : "Laser Scan"), this,
      &UrgNode::populateFrequencyStatus);
      parameters_callback_ = add_on_set_parameters_callback(
      std::bind(&UrgNode::validateParameters, this, std::placeholders::_1));
      post_parameters_callback_ = add_post_set_parameters_callback(
      std::bind(&UrgNode::commitParameters, this, std::placeholders::_1));
  });
}

void UrgNode::run()
{
  std::call_once(run_once_, [this] {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (!stop_.load()) {worker_ = std::thread(&UrgNode::worker, this);}
  });
}

UrgNode::~UrgNode()
{
  shutdown();
}

void UrgNode::shutdown()
{
  stop_.store(true);
  wake_.notify_all();
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (worker_.joinable()) {worker_.join();}
}

bool UrgNode::stopping()
{
  return stop_.load() || !get_node_base_interface()->get_context()->is_valid();
}

UrgNode::Config UrgNode::config() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return config_;
}

DriverSnapshot UrgNode::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

void UrgNode::applyParameters(Config & c, const std::vector<rclcpp::Parameter> & parameters)
{
  for (const auto & p : parameters) {
    const auto & name = p.get_name();
    if (name == "laser_frame_id") {c.frame = p.as_string();} else if (name == "error_limit") {
      if (p.as_int() < 0 || p.as_int() > 1000000) {
        throw std::invalid_argument("error_limit range 0..1000000");
      }
      c.error_limit = static_cast<int>(p.as_int());
    } else if (name == "default_user_latency") {
      c.latency = p.as_double();
    } else if (name == "angle_min") {c.angle_min = p.as_double();} else if (name == "angle_max") {
      c.angle_max = p.as_double();
    } else if (name == "cluster") {
      if (p.as_int() < 0 || p.as_int() > 99) {throw std::invalid_argument("cluster range 0..99");}
      c.cluster = static_cast<int>(p.as_int());
    } else if (name == "skip") {
      if (p.as_int() < 0 || p.as_int() > 9) {throw std::invalid_argument("skip range 0..9");}
      c.skip = static_cast<int>(p.as_int());
    }
  }
}

std::string UrgNode::validate(const Config & c)
{
  if (c.frame.empty()) {return "laser_frame_id must be nonempty";}
  if (c.ip_port < 1 || c.ip_port > 65535) {return "ip_port range 1..65535";}
  if (c.serial_port.empty() && c.ip_address.empty()) {return "A connection endpoint is required";}
  if (c.serial_baud != 4800 && c.serial_baud != 9600 && c.serial_baud != 19200 &&
    c.serial_baud != 38400 && c.serial_baud != 57600 && c.serial_baud != 115200)
  {return "Unsupported serial_baud";}
  if (c.error_limit < 0 || c.cluster < 0 || c.cluster > 99 || c.skip < 0 || c.skip > 9) {
    return "Invalid error_limit, cluster or skip";
  }
  if (!std::isfinite(c.angle_min) || !std::isfinite(c.angle_max) ||
    c.angle_min < -2 * M_PI || c.angle_max > 2 * M_PI || c.angle_min >= c.angle_max)
  {return "Angles must be finite, ordered and within +/-2*pi";}
  if (!std::isfinite(c.latency) || std::abs(c.latency) > 60) {return "Latency range +/-60 seconds";}
  if (!std::isfinite(c.tolerance) || c.tolerance < 0 || c.tolerance >= 1 ||
    !std::isfinite(c.window) || c.window < 0.1 || c.window > 300)
  {return "Invalid diagnostics tolerance or window";}
  if (c.connect_timeout < 1 || c.connect_timeout > 60000 || c.read_timeout < 1 ||
    c.read_timeout > 60000 || c.initial_delay < 1 || c.max_delay < c.initial_delay ||
    c.max_delay > 3600000 || !std::isfinite(c.multiplier) || c.multiplier < 1 ||
    c.multiplier > 10 || !std::isfinite(c.jitter) || c.jitter < 0 || c.jitter > 1 ||
    c.max_recoveries < 0 || c.max_recoveries > 10 || c.watchdog < 1 || c.watchdog > 60000 ||
    c.stable_time < 1 || c.stable_time > 3600000 || c.log_throttle < 1)
  {return "Invalid timeout, backoff, recovery or watchdog setting";}
  return {};
}

rcl_interfaces::msg::SetParametersResult UrgNode::validateParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  try {
    auto next = config();
    applyParameters(next, parameters);
    result.reason = validate(next);
    const auto s = snapshot();
    if (result.reason.empty() && s.step_angle > 0) {
      const double first = std::clamp(next.angle_min, s.angle_min_limit, s.angle_max_limit);
      const double last = std::clamp(next.angle_max, s.angle_min_limit, s.angle_max_limit);
      const double count = std::round((last - s.angle_min_limit) / s.step_angle) -
        std::round((first - s.angle_min_limit) / s.step_angle);
      if (count < std::max(next.cluster, 1)) {
        result.reason = "Requested geometry yields fewer than two beams on this sensor";
      }
    }
    result.successful = result.reason.empty();
  } catch (const std::exception & e) {
    result.successful = false; result.reason = e.what();
  }
  return result;
}

void UrgNode::commitParameters(const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  applyParameters(config_, parameters);  // Only committed parameter transactions reach here.
  wake_.notify_all();
}

bool UrgNode::enqueueStatus(StatusCompletion completion)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (stop_.load() || snapshot_.state != ConnectionState::Streaming ||
    status_in_progress_ || status_request_) {return false;}
  status_request_ = std::move(completion);
  wake_.notify_all();
  return true;
}

void UrgNode::finishStatus(bool success, const std::string & reason)
{
  StatusCompletion completion;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    completion = std::move(status_request_);
    status_request_ = {};
    status_in_progress_ = false;
  }
  if (completion) {completion(success, reason);}
}

bool UrgNode::updateStatus()
{
  auto promise = std::make_shared<std::promise<bool>>();
  auto future = promise->get_future();
  if (!enqueueStatus([promise](bool success, const std::string &) {promise->set_value(success);})) {
    return false;
  }
  // At most a scan read, QT, two II queries, AR00, DL00 and a start write.
  const auto s = snapshot();
  const int scan_budget = s.expected_frequency > 0 ?
    static_cast<int>(std::ceil(2000.0 / s.expected_frequency)) : 0;
  const int budget = std::max(config().read_timeout, scan_budget);
  if (future.wait_for(Milliseconds(8 * budget + 100)) != std::future_status::ready) {
    return false;
  }
  return future.get();
}

void UrgNode::setState(ConnectionState state)
{
  ConnectionState previous;
  bool debug;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    previous = snapshot_.state;
    snapshot_.state = state;
    snapshot_.measurement_started = state == ConnectionState::Streaming;
    snapshot_.measurement = state == ConnectionState::Streaming ? MeasurementState::Active :
      ((state == ConnectionState::Disconnected || state == ConnectionState::Backoff) ?
      MeasurementState::Stopped : MeasurementState::Unknown);
    debug = config_.debug;
    if (state != ConnectionState::Streaming) {snapshot_.actual_frequency = 0;}
  }
  if (debug && previous != state) {
    RCLCPP_INFO(get_logger(), "state %s -> %s", stateName(previous), stateName(state));
  }
}

void UrgNode::configure(URGCWrapper & device, const Config & c)
{
  double lower = c.angle_min, upper = c.angle_max;
  if (!device.setAngleLimitsAndCluster(lower, upper, c.cluster)) {
    throw std::runtime_error("Requested scan geometry has fewer than two beams or is unsupported");
  }
  device.setSkip(c.skip);
  device.setFrameId(c.frame);
  device.setUserLatency(c.latency);
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.expected_frequency = 1.0 / (device.getScanPeriod() * (c.skip + 1));
  snapshot_.angle_min_limit = device.getAngleMinLimit();
  snapshot_.angle_max_limit = device.getAngleMaxLimit();
  snapshot_.step_angle = device.getAngleIncrement() / std::max(c.cluster, 1);
  snapshot_.user_latency = device.getUserLatency().seconds();
  snapshot_.system_latency = device.getComputedLatency().seconds();
}

void UrgNode::queryStatus(URGCWrapper & device, const Config & c)
{
  if (!device.refreshStatus()) {throw std::runtime_error("II query failed");}
  urg_node_msgs::msg::Status message;
  if (c.detailed) {
    URGStatus status;
    if (!device.getAR00Status(status)) {
      throw std::runtime_error("AR00 unsupported or invalid response");
    }
    message.operating_mode = status.operating_mode;
    message.error_status = status.error_status;
    message.error_code = status.error_code;
    message.lockout_status = status.lockout_status;
    UrgDetectionReport report;
    if (device.getDL00Status(report)) {
      message.area_number = report.area;
      message.distance = report.distance;
      message.angle = report.angle;
    }
  }
  status_pub_->publish(message);
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.device_status = device.getSensorStatus();
  snapshot_.sensor_error = message.error_code;
  snapshot_.lockout = message.lockout_status;
}

void UrgNode::worker() noexcept
{
  try {
    auto c = config();
    double backoff = c.initial_delay;
    const auto seed = static_cast<uint32_t>(Steady::now().time_since_epoch().count()) ^
      static_cast<uint32_t>(std::hash<std::string>{}(c.ip_address + c.serial_port));
    std::mt19937 random(seed);  // Per instance; no entropy-device I/O on startup.
    auto last_log = Steady::time_point::min();
    const std::string endpoint = c.ip_address.empty() ? c.serial_port :
      c.ip_address + ":" + std::to_string(c.ip_port);
    auto log_failure = [&](const std::string & operation, const std::string & reason) {
        const auto now = Steady::now();
        if (last_log == Steady::time_point::min() ||
          now - last_log >= Milliseconds(c.log_throttle))
        {
          const auto s = snapshot();
          const double age = s.last_valid_scan == Steady::time_point{} ? -1.0 :
          std::chrono::duration<double>(now - s.last_valid_scan).count();
          RCLCPP_WARN(get_logger(),
            "%s device=%s model=%s firmware=%s state=%s op=%s: %s "
            "consecutive=%lu recovery=%lu reconnect=%lu scan_age=%.3fs",
            endpoint.c_str(), s.device_id.c_str(), s.product.c_str(), s.firmware.c_str(),
            stateName(s.state), operation.c_str(), reason.c_str(),
            static_cast<uint64_t>(s.consecutive_errors),
            static_cast<uint64_t>(s.recovery_attempts),
            static_cast<uint64_t>(s.reconnect_attempts), age);
          last_log = now;
        }
      };
    while (!stopping()) {
      std::unique_ptr<URGCWrapper> device;
      try {
        c = config();
        setState(ConnectionState::Connecting);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++snapshot_.reconnect_attempts;
          snapshot_.last_operation = "open";
        }
        IOOptions options;
        options.connection_timeout_ms = c.connect_timeout;
        options.read_timeout_ms = c.read_timeout;
        options.cancelled = [this] {return stopping();};
        options.clock = get_clock();
        bool intensity = c.intensity, multiecho = c.multiecho;
        if (c.ip_address.empty()) {
          device = std::make_unique<URGCWrapper>(SerialConnection{c.serial_port, c.serial_baud},
            intensity, multiecho, get_logger(), c.debug, options);
        } else {
          device = std::make_unique<URGCWrapper>(EthernetConnection{c.ip_address, c.ip_port},
            intensity, multiecho, get_logger(), c.debug, options);
        }
        setState(ConnectionState::Connected);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          snapshot_.vendor = device->getVendorName();
          snapshot_.product = device->getProductName();
          snapshot_.firmware = device->getFirmwareVersion();
          snapshot_.firmware_date = device->getFirmwareDate();
          snapshot_.protocol = device->getProtocolVersion();
          snapshot_.device_id = device->getDeviceID();
          snapshot_.device_status = device->getSensorStatus();
          snapshot_.sensor_error = 0;
          snapshot_.lockout = false;
        }
        setState(ConnectionState::Configuring);
        configure(*device, c);
        if (c.calibrate && !stopping()) {
          setState(ConnectionState::Calibrating);
          device->computeLatency(10);
          configure(*device, c);
        }
        if (c.detailed && !stopping()) {
          try {
            queryStatus(*device, c);
          } catch (const std::exception & error) {
            if (!device->canQuery()) {throw;}
            log_failure("initial status", error.what());
          }
        }
        if (stopping()) {break;}
        setState(ConnectionState::Starting);
        device->start();
        bool first_scan = true, recovering = false;
        int recoveries = 0;
        auto stable_since = Steady::time_point{};
        const auto started_at = Steady::now();
        std::deque<Steady::time_point> scan_times;
        sensor_msgs::msg::MultiEchoLaserScan echoes;
        while (!stopping()) {
          const auto next = config();
          if (next.angle_min != c.angle_min || next.angle_max != c.angle_max ||
            next.cluster != c.cluster || next.skip != c.skip)
          {
            setState(ConnectionState::Configuring);
            device->stop();
            configure(*device, next);
            scan_times.clear();
            stable_since = {};
            device->start();
            setState(ConnectionState::Starting);
          } else {
            device->setFrameId(next.frame);
            device->setUserLatency(next.latency);
          }
          c = next;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.user_latency = c.latency;
            status_in_progress_ = static_cast<bool>(status_request_);
          }
          bool query;
          {std::lock_guard<std::mutex> lock(mutex_); query = status_in_progress_;}
          if (query) {
            // Requests admitted in STREAMING may become stale before worker acceptance.
            if (snapshot().state != ConnectionState::Streaming) {
              finishStatus(false, "Connection changed state before status request was processed");
            } else {
              setState(ConnectionState::Configuring);
              std::string status_error;
              try {
                device->stop();
                queryStatus(*device, c);
              } catch (const std::exception & error) {
                if (!device->canQuery()) {throw;}
                status_error = error.what();
              }
              device->start();
              setState(ConnectionState::Starting);
              scan_times.clear();
              stable_since = {};
              finishStatus(status_error.empty(), status_error.empty() ?
                "Status retrieved; awaiting validated measurement after restart" : status_error);
            }
          }
          ScanResult result;
          if (c.multiecho) {
            result = device->acquireScan(echoes);
            if (result.success && !stopping()) {echoes_pub_->publish(echoes);}
          } else {
            auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
            result = device->acquireScan(*scan);
            if (result.success && !stopping()) {laser_pub_->publish(std::move(scan));}
          }
          const auto now = Steady::now();
          if (stopping()) {break;}
          if (result.success) {
            if (stable_since == Steady::time_point{}) {stable_since = now;}
            scan_times.push_back(now);
            while (scan_times.size() > 2 &&
              std::chrono::duration<double>(now - scan_times.front()).count() > c.window)
            {scan_times.pop_front();}
            {
              std::lock_guard<std::mutex> lock(mutex_);
              ++snapshot_.scans;
              snapshot_.consecutive_errors = 0;
              snapshot_.last_valid_scan = now;
              snapshot_.actual_frequency = scan_times.size() < 2 ? 0 :
                (scan_times.size() - 1) /
                std::chrono::duration<double>(now - scan_times.front()).count();
              if (first_scan) {++snapshot_.successful_reconnects;}
              if (recovering) {++snapshot_.successful_recoveries;}
              snapshot_.last_operation = "scan";
            }
            if (first_scan && c.debug) {
              RCLCPP_INFO(get_logger(), "%s delivering validated measurements", endpoint.c_str());
            }
            first_scan = recovering = false;
            setState(ConnectionState::Streaming);
            if (now - stable_since >= Milliseconds(c.stable_time)) {
              backoff = c.initial_delay;
              recoveries = 0;
            }
            continue;
          }
          stable_since = {};
          scan_times.clear();
          {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.last_error = result;
            snapshot_.last_operation = "scan";
            ++snapshot_.scan_errors;
            ++snapshot_.consecutive_errors;
            snapshot_.actual_frequency = 0;
            if (result.category == ErrorCategory::Checksum) {++snapshot_.checksum_errors;}
            if (result.category == ErrorCategory::Protocol ||
              result.category == ErrorCategory::Sensor)
            {
              ++snapshot_.protocol_errors;
            }
            if (result.category == ErrorCategory::Timeout) {++snapshot_.timeouts;}
          }
          log_failure("scan",
              "code=" + std::to_string(result.error_code) + " " + result.description +
            " errno=" + std::to_string(result.transport_errno) + " read_ms=" +
            std::to_string(std::chrono::duration<double, std::milli>(result.duration).count()));
          const auto s = snapshot();
          const double watchdog = std::max(c.watchdog / 1000.0, 3.0 / s.expected_frequency);
          const auto reference = first_scan ? started_at : s.last_valid_scan;
          const bool stalled = std::chrono::duration<double>(now - reference).count() >= watchdog;
          // Even a timeout immediately degrades health. No II/status commands are issued here.
          setState(ConnectionState::Starting);
          if (!result.reconnect_required && !result.recovery_required && !stalled &&
            s.consecutive_errors <= static_cast<uint64_t>(c.error_limit)) {continue;}
          if (!result.reconnect_required && recoveries < c.max_recoveries) {
            setState(ConnectionState::Recovering);
            ++recoveries;
            {std::lock_guard<std::mutex> lock(mutex_); ++snapshot_.recovery_attempts;}
            if (device->recover() && !stopping()) {
              device->start();
              setState(ConnectionState::Starting);
              recovering = true;
              continue;
            }
          }
          {std::lock_guard<std::mutex> lock(mutex_); ++snapshot_.connection_failures;}
          break;
        }
        if (stopping() && device->isStarted()) {
          // Cancellation makes this bounded; transport cleanup never requires QT success.
          try {
            device->stop();
          } catch (const std::exception &) {
          }
        }
      } catch (const std::exception & e) {
        if (!stopping()) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            ++snapshot_.connection_failures;
            const auto * device_error = dynamic_cast<const DeviceError *>(&e);
            if (device_error) {
              snapshot_.last_error = device_error->result();
              snapshot_.last_operation = device_error->result().operation;
            } else {
              snapshot_.last_error = ScanResult{};
              snapshot_.last_error.category = ErrorCategory::Internal;
              snapshot_.last_error.description = e.what();
            }
          }
          log_failure(snapshot().last_operation, e.what());
        }
      } catch (...) {
        if (!stopping()) {log_failure("worker", "Unknown exception; discarding connection");}
      }
      // Only this worker ever owns a wrapper, including failed/replaced connections.
      device.reset();
      finishStatus(false,
          stopping() ? "Driver stopping" : "Connection failed during status request");
      if (stopping()) {break;}
      setState(ConnectionState::Backoff);
      const double factor = std::uniform_real_distribution<double>(1.0 - c.jitter,
          1.0 + c.jitter)(random);
      const int delay = std::clamp(static_cast<int>(backoff * factor), 1, c.max_delay);
      {
        std::unique_lock<std::mutex> lock(mutex_);
        snapshot_.reconnect_backoff_ms = delay;
        const auto deadline = Steady::now() + Milliseconds(delay);
        while (!stopping() && Steady::now() < deadline) {
          wake_.wait_until(lock, std::min(deadline, Steady::now() + Milliseconds(25)));
        }
      }
      backoff = std::min(static_cast<double>(c.max_delay), backoff * c.multiplier);
    }
    setState(ConnectionState::Stopping);
    finishStatus(false, "Driver stopping");
    setState(ConnectionState::Disconnected);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Worker exception contained: %s", e.what());
    try {
      setState(ConnectionState::Disconnected); finishStatus(false, e.what());
    } catch (...) {
    }
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "Unknown worker exception contained");
    try {
      setState(ConnectionState::Disconnected); finishStatus(false, "Worker exception");
    } catch (...) {
    }
  }
}

void UrgNode::populateFrequencyStatus(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  populateDiagnosticsStatus(stat);  // Same freshness gate; no device I/O.
  const auto s = snapshot();
  stat.add("Actual frequency (Hz)", s.actual_frequency);
  stat.add("Target frequency (Hz)", s.expected_frequency);
  stat.add("Events since startup", s.scans);
}

void UrgNode::populateDiagnosticsStatus(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  const auto s = snapshot();
  const auto c = config();
  const auto now = Steady::now();
  const double age = s.last_valid_scan == Steady::time_point{} ? -1 :
  std::chrono::duration<double>(now - s.last_valid_scan).count();
  const double watchdog = s.expected_frequency > 0 ?
    std::max(c.watchdog / 1000.0, 3.0 / s.expected_frequency) : c.watchdog / 1000.0;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  stat.hardware_id = s.device_id.empty() ? "not connected" : s.device_id;
  if (s.state != ConnectionState::Streaming || age < 0 || age > watchdog || s.consecutive_errors) {
    stat.summary(Status::ERROR, std::string(stateName(s.state)) + ": no healthy validated stream");
  } else if (s.sensor_error || s.lockout) {
    stat.summary(Status::ERROR, "Sensor reports an error or lockout");
  } else if (s.actual_frequency < s.expected_frequency * (1 - c.tolerance)) {
    stat.summary(Status::WARN, "Validated scan frequency below expected rate");
  } else {
    stat.summary(Status::OK, "Streaming validated measurements");
  }
  stat.add("Connection State", stateName(s.state));
  stat.add("Measurement Started", s.measurement_started);
  stat.add("Measurement State", s.measurement == MeasurementState::Active ? "ACTIVE" :
    (s.measurement == MeasurementState::Stopped ? "STOPPED" : "UNKNOWN"));
  stat.add("IP Address", c.ip_address);
  stat.add("IP Port", c.ip_port);
  stat.add("Serial Port", c.serial_port);
  stat.add("Serial Baud", c.serial_baud);
  stat.add("Vendor Name", s.vendor);
  stat.add("Product Name", s.product);
  stat.add("Firmware Version", s.firmware);
  stat.add("Firmware Date", s.firmware_date);
  stat.add("Protocol Version", s.protocol);
  stat.add("Device ID", s.device_id);
  stat.add("Device Status", s.device_status);
  stat.add("Computed Latency", s.system_latency);
  stat.add("User Time Offset", s.user_latency);
  stat.add("Lidar Error Code", s.sensor_error);
  stat.add("Locked out", s.lockout);
  stat.add("Expected Scan Frequency", s.expected_frequency);
  stat.add("Actual Scan Frequency", s.actual_frequency);
  stat.add("Seconds Since Valid Scan", age);
  stat.add("Last Error", s.last_error.description);
  stat.add("Last URG Error Code", s.last_error.error_code);
  stat.add("Last Transport Errno", s.last_error.transport_errno);
  stat.add("Last SCIP Status", s.last_error.sensor_status);
  stat.add("Last Operation", s.last_operation);
  stat.add("Last Read Duration ms",
      std::chrono::duration<double, std::milli>(s.last_error.duration).count());
  stat.add("Valid Scans", s.scans);
  stat.add("Consecutive Scan Errors", s.consecutive_errors);
  stat.add("Scan Retrieve Error Count", s.scan_errors);
  stat.add("Checksum Errors", s.checksum_errors);
  stat.add("Read Timeouts", s.timeouts);
  stat.add("Protocol Errors", s.protocol_errors);
  stat.add("Connection Failures", s.connection_failures);
  stat.add("Recovery Attempts", s.recovery_attempts);
  stat.add("Successful Recoveries", s.successful_recoveries);
  stat.add("Reconnect Attempts", s.reconnect_attempts);
  stat.add("Successful Reconnects", s.successful_reconnects);
  stat.add("Reconnect Backoff ms", s.reconnect_backoff_ms);
  stat.add("Driver Uptime seconds", std::chrono::duration<double>(now - start_time_).count());
}
}  // namespace urg_node

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(urg_node::UrgNode)
