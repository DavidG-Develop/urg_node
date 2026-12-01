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
 * Author: Chad Rockey, Mike O'Driscoll
 */

#include "urg_node/urg_c_wrapper.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "boost/crc.hpp"
#include "urg_c/urg_errno.h"
#include "urg_c/urg_sensor.h"
#include "urg_c/urg_utils.h"

namespace urg_node
{
namespace
{
constexpr double pi = 3.14159265358979323846;

uint16_t crc(const std::string & text)
{
  boost::crc_optimal<16, 0x1021, 0, 0, true, true> value;
  value.process_bytes(text.data(), text.size());
  return value.checksum();
}

bool hex(const std::string & text, size_t offset, size_t size, uint16_t & value)
{
  if (offset > text.size() || size > text.size() - offset) {return false;}
  const auto parsed = std::from_chars(text.data() + offset, text.data() + offset + size, value, 16);
  return parsed.ec == std::errc() && parsed.ptr == text.data() + offset + size;
}

rclcpp::Duration median(std::vector<int64_t> & samples)
{
  if (samples.empty()) {throw std::invalid_argument("Calibration requires samples");}
  auto mid = samples.begin() + samples.size() / 2;
  std::nth_element(samples.begin(), mid, samples.end());
  return rclcpp::Duration::from_nanoseconds(*mid);
}
}  // namespace

struct URGCWrapper::Device
{
  urg_t urg{};
  std::vector<long> distance;  // NOLINT(runtime/int)
  std::vector<unsigned short> intensity;  // NOLINT(runtime/int)
  Device() {urg.connection.serial.fd = -1; urg.connection.tcpclient.sock_desc = -1;}
  ~Device() {urg_abort(&urg);}
};

URGCWrapper::URGCWrapper(
  const EthernetConnection & connection, bool & intensity, bool & multiecho,
  const rclcpp::Logger & logger, bool debug, IOOptions options)
: device_(std::make_unique<Device>()), ip_address_(connection.ip_address),
  ip_port_(connection.ip_port), logger_(logger), debug_connection_(debug),
  options_(std::move(options))
{
  open(intensity, multiecho);
}

URGCWrapper::URGCWrapper(
  const SerialConnection & connection, bool & intensity, bool & multiecho,
  const rclcpp::Logger & logger, bool debug, IOOptions options)
: device_(std::make_unique<Device>()), serial_port_(connection.serial_port),
  serial_baud_(connection.serial_baud), logger_(logger), debug_connection_(debug),
  options_(std::move(options))
{
  open(intensity, multiecho);
}

void URGCWrapper::open(bool intensity, bool multiecho)
{
  if (options_.read_timeout_ms < 1 || options_.connection_timeout_ms < 1) {
    throw std::invalid_argument("I/O timeouts must be positive");
  }
  if (!options_.clock) {options_.clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);}
  urg_io_options_t io{options_.connection_timeout_ms, options_.read_timeout_ms,
    [](void * context) -> int {
      const auto * self = static_cast<URGCWrapper *>(context);
      try {
        return self->options_.cancelled && self->options_.cancelled();
      } catch (...) {
        return 1;
      }
    }, this};
  const auto begin = std::chrono::steady_clock::now();
  const bool ethernet = !ip_address_.empty();
  const int result = urg_open_with_options(&device_->urg, ethernet ? URG_ETHERNET : URG_SERIAL,
    ethernet ? ip_address_.c_str() : serial_port_.c_str(), ethernet ? ip_port_ : serial_baud_, &io);
  const int socket_error = errno;
  if (debug_connection_) {
    RCLCPP_INFO(logger_, "open endpoint=%s:%d code=%d errno=%d elapsed_ms=%.1f",
      ethernet ? ip_address_.c_str() : serial_port_.c_str(), ethernet ? ip_port_ : serial_baud_,
      result, socket_error, std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count());
  }
  if (result < 0) {
    ScanResult failure;
    failure.operation = "open";
    failure.error_code = result;
    failure.transport_errno = socket_error;
    failure.category = ErrorCategory::Connection;
    failure.reconnect_required = true;
    failure.description = "urg_open code=" + std::to_string(result) + " " +
      urg_error(&device_->urg) + " errno=" + std::to_string(socket_error);
    throw DeviceError(std::move(failure));
  }
  synchronized_ = true;
  initialize(intensity, multiecho);
}

void URGCWrapper::fail(const std::string & operation, int code)
{
  ScanResult failure;
  failure.operation = operation;
  failure.error_code = code;
  failure.transport_errno = device_->urg.connection.io.last_errno;
  failure.sensor_status = device_->urg.last_status;
  failure.category = code == URG_SEND_ERROR || code == URG_NOT_CONNECTED ?
    ErrorCategory::Connection : ErrorCategory::Protocol;
  failure.reconnect_required = true;
  failure.description = operation + " failed code=" + std::to_string(code) + " " +
    urg_error(&device_->urg);
  throw DeviceError(std::move(failure));
}

void URGCWrapper::initialize(bool intensity, bool multiecho)
{
  auto & urg = device_->urg;
  const int capacity = urg_max_data_size(&urg);
  if (capacity < 2 || capacity > 10000) {throw std::runtime_error("Invalid sensor capacity");}
  device_->distance.resize(static_cast<size_t>(capacity) * URG_MAX_ECHO);
  device_->intensity.resize(device_->distance.size());
  first_step_ = urg.first_data_index - urg.front_data_index;
  last_step_ = urg.last_data_index - urg.front_data_index;
  use_intensity_ = intensity;
  use_multiecho_ = multiecho;
  measurement_type_ = multiecho ? (intensity ? URG_MULTIECHO_INTENSITY : URG_MULTIECHO) :
    (intensity ? URG_DISTANCE_INTENSITY : URG_DISTANCE);

  auto query = [&urg](const char * value) {
      const std::string result(value ? value : "receive error.");
      if (result == "receive error." || result == "not connected.") {
        ScanResult failure;
        failure.error_code = urg.last_errno ? urg.last_errno : URG_INVALID_RESPONSE;
        failure.operation = "metadata";
        failure.transport_errno = urg.connection.io.last_errno;
        failure.description = "Metadata query failed: " + std::string(urg_error(&urg));
        failure.category = ErrorCategory::Protocol;
        failure.reconnect_required = true;
        throw DeviceError(std::move(failure));
      }
      return result;
    };
  vendor_ = query(urg_sensor_vendor(&urg));
  product_ = query(urg_sensor_product_type(&urg));
  firmware_ = query(urg_sensor_firmware_version(&urg));
  firmware_date_ = query(urg_sensor_firmware_date(&urg));
  protocol_ = query(urg_sensor_protocol_version(&urg));
  id_ = query(urg_sensor_serial_id(&urg));
  if (!refreshStatus()) {throw std::runtime_error("Initial status query failed");}
  // Validate the requested combination. Communication errors never silently change modes.
  if (intensity || multiecho) {
    start();
    const auto result = read();
    if (!result.success) {
      throw std::runtime_error("Requested measurement mode failed: " + result.description +
              " code=" + std::to_string(result.error_code) + " SCIP=" + result.sensor_status);
    }
    stop();
    previous_sensor_stamp_ = -1;
    first_header_steady_ns_ = sensor_elapsed_ns_ = 0;
  }
}

URGCWrapper::~URGCWrapper() noexcept = default;

void URGCWrapper::close() noexcept
{
  urg_abort(&device_->urg);
  started_ = synchronized_ = false;
}

void URGCWrapper::start()
{
  if (started_) {return;}
  if (!synchronized_) {throw std::runtime_error("Cannot start an unsynchronized connection");}
  auto & urg = device_->urg;
  const int result = urg_start_measurement(&urg,
    static_cast<urg_measurement_type_t>(measurement_type_), URG_SCAN_INFINITY, skip_);
  if (result < 0) {
    synchronized_ = false;
    fail("start", result);
  }
  started_ = true;  // Command sent, health is established only by read().
  received_scan_ = false;
}

void URGCWrapper::stop()
{
  if (!started_ && synchronized_) {return;}
  if (!recover()) {
    fail("stop", device_->urg.last_errno);
  }
}

bool URGCWrapper::recover()
{
  auto & urg = device_->urg;
  started_ = synchronized_ = false;
  if (!urg.is_active) {return false;}
  const int result = urg_recover_measurement(&urg);
  const int transport_error = urg.connection.io.last_errno;
  if (result < 0) {
    // Preserve the scan's original last_result_. Recovery failure is logged independently.
    RCLCPP_WARN(logger_, "QT recovery failed code=%d error=%s errno=%d", result,
      urg_error(&urg), transport_error);
    return false;
  }
  synchronized_ = true;
  return true;
}

bool URGCWrapper::isStarted() const {return started_;}

ScanResult URGCWrapper::read()
{
  auto & urg = device_->urg;
  if (!started_) {
    ScanResult result;
    result.operation = "scan";
    result.error_code = URG_INVALID_PARAMETER;
    result.description = "Measurement not started";
    result.category = ErrorCategory::Configuration;
    result.measurement = MeasurementState::Stopped;
    result.connection_usable = urg.is_active;
    result.protocol_synchronized = synchronized_;
    result.recovery_required = !synchronized_;
    result.reconnect_required = !urg.is_active;
    last_result_ = result;
    return result;
  }
  const auto start = std::chrono::steady_clock::now();
  const int64_t begin_ns = urg_monotonic_ns();
  const auto ros_begin = options_.clock->now();
  long timestamp = 0;  // NOLINT(runtime/int)
  unsigned long long host_timestamp = 0;  // NOLINT(runtime/int)
  int beams = URG_NOT_CONNECTED;
  if (started_) {
    switch (measurement_type_) {
      case URG_DISTANCE:
        beams = urg_get_distance(&urg, device_->distance.data(), &timestamp, &host_timestamp);
        break;
      case URG_DISTANCE_INTENSITY:
        beams = urg_get_distance_intensity(&urg, device_->distance.data(),
          device_->intensity.data(),
          &timestamp, &host_timestamp); break;
      case URG_MULTIECHO:
        beams = urg_get_multiecho(&urg, device_->distance.data(), &timestamp, &host_timestamp);
        break;
      case URG_MULTIECHO_INTENSITY:
        beams = urg_get_multiecho_intensity(&urg, device_->distance.data(),
          device_->intensity.data(),
          &timestamp, &host_timestamp); break;
      default: beams = URG_INVALID_PARAMETER;
    }
  }
  // No URG calls before capturing the original error and transport state.
  ScanResult result;
  result.operation = "scan";
  result.error_code = beams < 0 ? beams : 0;
  result.transport_errno = urg.connection.io.last_errno;
  result.description = beams < 0 ? urg_error(&urg) : "measurement stopped";
  result.sensor_status = urg.last_status;
  result.beams = beams > 0 ? beams : 0;
  result.duration = std::chrono::steady_clock::now() - start;
  const int expected = (last_step_ - first_step_) / cluster_ + 1;
  const auto delta = (timestamp - previous_sensor_stamp_ + (1L << 24)) % (1L << 24);
  const bool invalid_timestamp = previous_sensor_stamp_ >= 0 && (delta == 0 || delta >= (1L << 23));
  const bool delayed = first_header_steady_ns_ != 0 &&
    urg.timestamp_steady_ns - first_header_steady_ns_ - sensor_elapsed_ns_ - delta * 1000000LL >
    static_cast<int64_t>(options_.read_timeout_ms) * 1000000LL;
  if (beams > 0 && (beams != expected || static_cast<size_t>(beams) *
    (use_multiecho_ ? URG_MAX_ECHO : 1) > device_->distance.size()))
  {
    result.error_code = URG_INVALID_RESPONSE;
    result.description = "Invalid beam count";
  } else if (beams > 0 && invalid_timestamp) {
    result.error_code = URG_INVALID_RESPONSE;
    result.description = "Repeated or backward sensor timestamp";
  } else if (beams > 0 && delayed) {
    result.error_code = URG_INVALID_RESPONSE;
    result.description = "Sensor timestamp lag exceeds read timeout; rejecting delayed data";
  } else if (beams > 0) {
    if (first_header_steady_ns_ == 0) {first_header_steady_ns_ = urg.timestamp_steady_ns;} else {
      sensor_elapsed_ns_ += delta * 1000000LL;
    }
    result.success = true;
    result.description = "valid scan";
    result.connection_usable = result.protocol_synchronized = true;
    result.measurement = MeasurementState::Active;
    synchronized_ = true;
    scan_stamp_ns_ = (options_.clock->get_clock_type() == RCL_ROS_TIME &&
      options_.clock->ros_time_is_active()) ? options_.clock->now().nanoseconds() :
      ros_begin.nanoseconds() + (urg.timestamp_steady_ns - begin_ns);
    previous_sensor_stamp_ = timestamp;
    if (debug_connection_ && !received_scan_) {
      RCLCPP_INFO(logger_, "First validated scan beams=%d sensor_ms=%ld read_ms=%.2f",
        beams, timestamp, std::chrono::duration<double, std::milli>(result.duration).count());
    }
    received_scan_ = true;
  }
  if (!result.success) {
    switch (result.error_code) {
      case URG_CHECKSUM_ERROR: result.category = ErrorCategory::Checksum; break;
      case URG_NO_RESPONSE: result.category = result.transport_errno == ECANCELED ?
          ErrorCategory::Internal : ErrorCategory::Timeout; break;
      case URG_NOT_CONNECTED:
      case URG_SEND_ERROR:
      case URG_RECEIVE_ERROR: result.category = ErrorCategory::Connection; break;
      case URG_INVALID_PARAMETER:
      case URG_SCANNING_PARAMETER_ERROR: result.category = ErrorCategory::Configuration; break;
      case URG_NOT_IMPLEMENTED: result.category = ErrorCategory::Unsupported; break;
      case URG_SENSOR_ERROR: result.category = ErrorCategory::Sensor; break;
      default: result.category = ErrorCategory::Protocol;
    }
    result.connection_usable = urg.is_active && result.category != ErrorCategory::Connection;
    result.protocol_synchronized = beams == 0 ||
      (result.category == ErrorCategory::Timeout && urg.connection.io.bytes_received == 0);
    result.measurement = beams == 0 ? MeasurementState::Stopped : MeasurementState::Unknown;
    result.reconnect_required = !result.connection_usable;
    result.recovery_required = !result.protocol_synchronized || beams == 0;
    synchronized_ = result.protocol_synchronized;
    if (result.recovery_required || result.reconnect_required) {started_ = false;}
  }
  last_result_ = result;
  return result;
}

rclcpp::Time URGCWrapper::scanStamp() const
{
  return rclcpp::Time(scan_stamp_ns_, options_.clock->get_clock_type()) +
         system_latency_ + user_latency_ + getAngularTimeOffset();
}

ScanResult URGCWrapper::acquireScan(sensor_msgs::msg::LaserScan & msg)
{
  if (use_multiecho_) {throw std::logic_error("Single echo output for multi echo mode");}
  auto result = read();
  if (!result.success) {return result;}
  msg.header.frame_id = frame_id_;
  msg.header.stamp = scanStamp();
  msg.angle_min = getAngleMin();
  msg.angle_increment = getAngleIncrement();
  msg.angle_max = msg.angle_min + (result.beams - 1) * msg.angle_increment;
  msg.scan_time = getScanPeriod() * (skip_ + 1);
  msg.time_increment = getTimeIncrement();
  msg.range_min = getRangeMin();
  msg.range_max = getRangeMax();
  msg.ranges.resize(result.beams);
  msg.intensities.resize(use_intensity_ ? result.beams : 0);
  for (int i = 0; i < result.beams; ++i) {
    msg.ranges[i] = device_->distance[i] ? static_cast<float>(device_->distance[i]) / 1000.0f :
      std::numeric_limits<float>::quiet_NaN();
    if (use_intensity_) {msg.intensities[i] = device_->distance[i] ? device_->intensity[i] : 0.0f;}
  }
  return result;
}

ScanResult URGCWrapper::acquireScan(sensor_msgs::msg::MultiEchoLaserScan & msg)
{
  if (!use_multiecho_) {throw std::logic_error("Multi echo output for single echo mode");}
  auto result = read();
  if (!result.success) {return result;}
  msg.header.frame_id = frame_id_;
  msg.header.stamp = scanStamp();
  msg.angle_min = getAngleMin();
  msg.angle_increment = getAngleIncrement();
  msg.angle_max = msg.angle_min + (result.beams - 1) * msg.angle_increment;
  msg.scan_time = getScanPeriod() * (skip_ + 1);
  msg.time_increment = getTimeIncrement();
  msg.range_min = getRangeMin();
  msg.range_max = getRangeMax();
  msg.ranges.resize(result.beams);
  msg.intensities.resize(use_intensity_ ? result.beams : 0);
  for (int i = 0; i < result.beams; ++i) {
    auto & ranges = msg.ranges[i].echoes;
    ranges.clear();
    if (use_intensity_) {msg.intensities[i].echoes.clear();}
    for (int j = 0; j < URG_MAX_ECHO; ++j) {
      const auto index = static_cast<size_t>(URG_MAX_ECHO * i + j);
      if (!device_->distance[index]) {break;}
      ranges.push_back(static_cast<float>(device_->distance[index]) / 1000.0f);
      if (use_intensity_) {msg.intensities[i].echoes.push_back(device_->intensity[index]);}
    }
  }
  return result;
}

double URGCWrapper::getRangeMin() const {return device_->urg.min_distance / 1000.0;}
double URGCWrapper::getRangeMax() const {return device_->urg.max_distance / 1000.0;}
double URGCWrapper::getAngleMin() const {return urg_step2rad(&device_->urg, first_step_);}
double URGCWrapper::getAngleMax() const
{
  return getAngleMin() + ((last_step_ - first_step_) / cluster_) * getAngleIncrement();
}
double URGCWrapper::getAngleMinLimit() const
{
  return urg_step2rad(&device_->urg, device_->urg.first_data_index - device_->urg.front_data_index);
}
double URGCWrapper::getAngleMaxLimit() const
{
  return urg_step2rad(&device_->urg, device_->urg.last_data_index - device_->urg.front_data_index);
}
double URGCWrapper::getAngleIncrement() const
{
  return cluster_ * 2.0 * pi / device_->urg.area_resolution;
}
double URGCWrapper::getScanPeriod() const {return device_->urg.scan_usec * 1e-6;}
double URGCWrapper::getTimeIncrement() const
{
  return cluster_ * getScanPeriod() / device_->urg.area_resolution;
}
std::string URGCWrapper::getVendorName() {return vendor_;}
std::string URGCWrapper::getProductName() {return product_;}
std::string URGCWrapper::getFirmwareVersion() {return firmware_;}
std::string URGCWrapper::getFirmwareDate() {return firmware_date_;}
std::string URGCWrapper::getProtocolVersion() {return protocol_;}
std::string URGCWrapper::getDeviceID() {return id_;}
std::string URGCWrapper::getSensorStatus() {return status_;}
std::string URGCWrapper::getSensorState() {return state_;}

bool URGCWrapper::refreshStatus()
{
  if (started_ || !synchronized_) {return false;}
  const char * status = urg_sensor_status(&device_->urg);
  if (!status || std::string(status) == "receive error." ||
    std::string(status) == "not connected.")
  {
    synchronized_ = false;
    return false;
  }
  status_ = status;
  const char * state = urg_sensor_state(&device_->urg);
  if (!state || std::string(state) == "receive error.") {synchronized_ = false; return false;}
  state_ = state;
  return true;
}

void URGCWrapper::setUserLatency(double latency)
{
  if (!std::isfinite(latency) || std::abs(latency) > 60) {
    throw std::invalid_argument("default_user_latency must be finite and within +/-60 seconds");
  }
  user_latency_ = rclcpp::Duration::from_seconds(latency);
}

bool URGCWrapper::setAngleLimitsAndCluster(double & minimum, double & maximum, int cluster)
{
  if (started_ || !synchronized_ || !std::isfinite(minimum) || !std::isfinite(maximum) ||
    minimum >= maximum || cluster < 0 || cluster > 99) {return false;}
  const int effective_cluster = cluster == 0 ? 1 : cluster;
  auto & urg = device_->urg;
  const double lower = std::clamp(minimum, getAngleMinLimit(), getAngleMaxLimit());
  const double upper = std::clamp(maximum, getAngleMinLimit(), getAngleMaxLimit());
  const int first = urg_rad2step(&urg, lower);
  const int last = urg_rad2step(&urg, upper);
  if (first >= last || (last - first) / effective_cluster < 1 ||
    urg_set_scanning_parameter(&urg, first, last, cluster) < 0) {return false;}
  first_step_ = first;
  last_step_ = last;
  cluster_ = effective_cluster;
  minimum = getAngleMin();
  maximum = getAngleMax();
  return true;
}

void URGCWrapper::setSkip(int skip)
{
  if (started_ || skip < 0 || skip > 9) {
    throw std::invalid_argument("Invalid skip or active measurement");
  }
  skip_ = skip;
}

rclcpp::Duration URGCWrapper::getAngularTimeOffset() const
{
  return rclcpp::Duration::from_seconds((getAngleMin() + pi) / (2.0 * pi) * getScanPeriod());
}

std::string URGCWrapper::sendCommand(const std::string & command)
{
  if (started_ || !synchronized_) {return {};}
  auto & connection = device_->urg.connection;
  urg_io_begin(&connection.io, options_.read_timeout_ms);
  synchronized_ = false;
  if (connection_write(&connection, command.data(), static_cast<int>(command.size())) !=
    static_cast<int>(command.size())) {return {};}
  auto read_exact = [&connection](char * buffer, size_t count) {
      size_t used = 0;
      while (used < count) {
        const int n = connection_read(&connection, buffer + used, static_cast<int>(count - used),
          0);
        if (n <= 0) {return false;}
        used += static_cast<size_t>(n);
      }
      return true;
    };
  std::string result(5, '\0');
  uint16_t size = 0;
  if (!read_exact(result.data(), result.size()) || result[0] != '\x02' ||
    !hex(result, 1, 4, size) || size < 16 || size > 10000) {return {};}
  result.resize(size);
  if (!read_exact(result.data() + 5, size - 5) || result.back() != '\x03') {return {};}
  // Frame checksum and command matching must also pass before issuing more commands.
  std::string body;
  if (!validateStatusFrame(result, command.substr(5, 4), 10, body)) {return {};}
  synchronized_ = true;
  return result;
}

bool URGCWrapper::validateStatusFrame(
  const std::string & response, const std::string & command,
  size_t minimum, std::string & body) const
{
  if (response.size() < minimum + 6 || response.front() != '\x02' || response.back() != '\x03') {
    return false;
  }
  uint16_t size = 0, expected_crc = 0;
  if (!hex(response, 1, 4, size) || size != response.size() ||
    !hex(response, response.size() - 5, 4, expected_crc)) {return false;}
  body = response.substr(1, response.size() - 6);
  return body.size() >= minimum && body.compare(4, 4, command) == 0 && crc(body) == expected_crc;
}

bool URGCWrapper::getAR00Status(URGStatus & status)
{
  const auto response = sendCommand("\x02" "000EAR00A012" "\x03");
  std::string body;
  if (!validateStatusFrame(response, "AR00", 17, body)) {return false;}
  URGStatus value;
  uint16_t error = 0, lockout = 0;
  if (!hex(body, 8, 2, value.status) || value.status != 0 ||
    !hex(body, 10, 1, value.operating_mode) || !hex(body, 11, 2, value.area_number) ||
    !hex(body, 13, 1, error) || error > 1 || !hex(body, 14, 2, value.error_code) ||
    !hex(body, 16, 1, lockout) || lockout > 1) {synchronized_ = false; return false;}
  ++value.area_number;
  if (value.error_code) {value.error_code += 0x40;}
  value.error_status = error != 0;
  value.lockout_status = lockout != 0;
  status = value;
  return true;
}

bool URGCWrapper::getDL00Status(UrgDetectionReport & report)
{
  const auto response = sendCommand("\x02" "000EDL005BCB" "\x03");
  std::string body;
  if (!validateStatusFrame(response, "DL00", 10 + 30 * 64, body)) {return false;}
  uint16_t status = 0;
  if (!hex(body, 8, 2, status) || status) {return false;}
  UrgDetectionReport previous;
  for (size_t i = 0; i < 30; ++i) {
    const size_t offset = 10 + i * 64;
    uint16_t area = 0, distance = 0, step = 0;
    if (!hex(body, offset, 2, area) || !hex(body, offset + 4, 4, distance) ||
      !hex(body, offset + 8, 4, step)) {synchronized_ = false; return false;}
    if (area == 0xff) {
      if (i == 0) {return false;}  // Empty report, no iterator arithmetic.
      report = previous;
      ++report.area;
      return true;
    }
    previous.status = status;
    previous.area = area;
    previous.distance = distance;
    previous.angle = static_cast<float>(step) / 8.0f;
  }
  return false;  // Missing circular-buffer marker.
}

rclcpp::Duration URGCWrapper::getNativeClockOffset(size_t count)
{
  if (started_ || !synchronized_ || count == 0) {
    throw std::runtime_error("Invalid calibration state");
  }
  auto & urg = device_->urg;
  if (urg_start_time_stamp_mode(&urg) < 0) {throw std::runtime_error("TM0 failed");}
  try {
    std::vector<int64_t> samples;
    for (size_t i = 0; i < count; ++i) {
      const auto request = std::chrono::system_clock::now().time_since_epoch();
      const long timestamp = urg_time_stamp(&urg);  // NOLINT(runtime/int)
      const auto response = std::chrono::system_clock::now().time_since_epoch();
      if (timestamp < 0) {throw std::runtime_error("TM1 failed");}
      const int64_t before = std::chrono::duration_cast<std::chrono::nanoseconds>(request).count();
      const int64_t after = std::chrono::duration_cast<std::chrono::nanoseconds>(response).count();
      samples.push_back(timestamp * 1000000LL - (before + (after - before) / 2));
    }
    if (urg_stop_time_stamp_mode(&urg) < 0) {throw std::runtime_error("TM2 failed");}
    return median(samples);
  } catch (...) {
    close();  // No further commands on a failed calibration stream.
    throw;
  }
}

rclcpp::Duration URGCWrapper::getTimeStampOffset(size_t count)
{
  if (count == 0) {throw std::invalid_argument("Calibration requires samples");}
  start();
  try {
    std::vector<int64_t> samples;
    for (size_t i = 0; i < count; ++i) {
      const auto result = read();
      if (!result.success) {
        throw std::runtime_error("Calibration scan failed: " + result.description);
      }
      samples.push_back(previous_sensor_stamp_ * 1000000LL - scan_stamp_ns_);
    }
    stop();
    return median(samples);
  } catch (...) {
    close(); throw;
  }
}

rclcpp::Duration URGCWrapper::computeLatency(size_t count)
{
  if (count == 0 || count > 1000) {throw std::invalid_argument("Calibration sample count 1..1000");}
  if ((options_.clock->get_clock_type() == RCL_ROS_TIME && options_.clock->ros_time_is_active())) {
    throw std::runtime_error("Hardware latency calibration requires a wall-time ROS clock");
  }
  system_latency_ = rclcpp::Duration::from_nanoseconds(0);
  const auto origin = getNativeClockOffset(1);
  auto previous = rclcpp::Duration::from_nanoseconds(0);
  std::vector<int64_t> offsets;
  for (size_t i = 0; i < count; ++i) {
    const auto scan = getTimeStampOffset(1) - origin;
    const auto post = getNativeClockOffset(1) - origin;
    // Durations are nanoseconds, not seconds.
    const int64_t average = previous.nanoseconds() +
      (post.nanoseconds() - previous.nanoseconds()) / 2;
    offsets.push_back(scan.nanoseconds() - average);
    previous = post;
  }
  system_latency_ = median(offsets);
  if (std::abs(system_latency_.seconds()) > options_.read_timeout_ms / 1000.0) {
    close();
    throw std::runtime_error(
        "Invalid calibration: timestamp wrap, clock jump or excessive latency");
  }
  return system_latency_ + getAngularTimeOffset();
}
}  // namespace urg_node
