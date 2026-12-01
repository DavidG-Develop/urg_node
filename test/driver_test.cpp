#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "urg_node/urg_node.hpp"
#include "urg_c/urg_errno.h"
#include "urg_c/urg_sensor.h"
#include "urg_c/urg_ring_buffer.h"

using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;

void require(bool condition, const std::string & message)
{
  if (!condition) {throw std::runtime_error(message);}
}

size_t descriptors()
{
  return static_cast<size_t>(std::distance(std::filesystem::directory_iterator("/proc/self/fd"),
    std::filesystem::directory_iterator{}));
}

size_t threads()
{
  return static_cast<size_t>(std::distance(std::filesystem::directory_iterator("/proc/self/task"),
    std::filesystem::directory_iterator{}));
}

void unit()
{
  struct Buffer {char bytes[8]; char guard[16];} buffer{};
  std::memset(buffer.guard, 'x', sizeof(buffer.guard));
  ring_buffer_t ring;
  ring_initialize(&ring, buffer.bytes, 3);
  char out[8]{};
  require(ring_write(&ring, "123456", 6) == 6, "ring initial write");
  require(ring_read(&ring, out, 5) == 5, "ring read");
  require(ring_write(&ring, "abcd", 4) == 4, "ring wrap");
  require(ring_write(&ring, "ABCDEFGH", 8) == 2, "ring bound");
  for (char ch : buffer.guard) {
    require(ch == 'x', "ring guard overwritten");
  }
  require(urg_scip_decode("000", 3) == 0, "decode zero");
  require(urg_scip_decode("~~~", 3) < 0, "reject invalid encoded byte");
  int sockets[2];
  require(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets) == 0, "socketpair");
  const int small = 1024;
  setsockopt(sockets[0], SOL_SOCKET, SO_SNDBUF, &small, sizeof(small));
  std::string payload(500000, 'a');
  std::atomic<size_t> received{0};
  std::atomic_bool done{false};
  std::thread reader([&] {
      char bytes[317];
      while (!done.load()) {
        const auto n = read(sockets[1], bytes, sizeof(bytes));
        if (n > 0) {received += static_cast<size_t>(n);} else {std::this_thread::sleep_for(100us);}
        if (received == payload.size()) {break;}
      }
    });
  urg_io_t io;
  urg_io_init(&io, nullptr);
  urg_io_begin(&io, 3000);
  const int sent = urg_io_write(&io, sockets[0], payload.data(), payload.size(), 1);
  const auto deadline = Steady::now() + 1s;
  while (received != payload.size() && Steady::now() < deadline) {std::this_thread::sleep_for(1ms);}
  done = true;
  reader.join();
  close(sockets[0]);
  close(sockets[1]);
  require(sent == static_cast<int>(payload.size()) && received == payload.size(),
    "partial write lost bytes");
}

urg_node::IOOptions options(int timeout = 200)
{
  urg_node::IOOptions result;
  result.read_timeout_ms = timeout;
  result.connection_timeout_ms = timeout;
  return result;
}

void wrapper(const std::string & endpoint, int mode, const std::string & fault)
{
  bool intensity = (mode & 1) != 0, multi = (mode & 2) != 0;
  std::unique_ptr<urg_node::URGCWrapper> holder;
  if (endpoint.front() == '/') {
    holder = std::make_unique<urg_node::URGCWrapper>(urg_node::SerialConnection{endpoint, 115200},
      intensity, multi, rclcpp::get_logger("test_wrapper"), false, options());
  } else {
    holder = std::make_unique<urg_node::URGCWrapper>(
      urg_node::EthernetConnection{"127.0.0.1", std::stoi(endpoint)}, intensity, multi,
      rclcpp::get_logger("test_wrapper"), false, options());
  }
  auto & device = *holder;
  double lower = -3.14, upper = 3.14;
  const int cluster = fault == "cluster" ? 3 : 1;
  require(device.setAngleLimitsAndCluster(lower, upper, cluster), "configure geometry");
  device.setFrameId("laser");
  device.start();
  sensor_msgs::msg::LaserScan scan;
  sensor_msgs::msg::MultiEchoLaserScan echoes;
  auto acquire = [&] {return multi ? device.acquireScan(echoes) : device.acquireScan(scan);};
  auto first = acquire();
  require(first.success, "first scan: " + first.description);
  require(first.beams == (1008 / cluster + 1), "unexpected beam count");
  const auto before = Steady::now();
  auto second = acquire();
  require(Steady::now() - before < 500ms, "scan not bounded by operation deadline");
  if (fault != "normal" && fault != "fragment" && fault != "coalesce" &&
    fault != "cluster" && fault != "wrap" && fault.find("detailed") != 0)
  {
    require(!second.success, "faulty scan accepted");
    if (fault == "checksum" || fault == "timestamp_checksum") {
      require(second.error_code == URG_CHECKSUM_ERROR, "lost checksum code");
      require(second.category == urg_node::ErrorCategory::Checksum, "lost error category");
    }
    if (fault == "disconnect") {require(second.reconnect_required, "EOF not a connection failure");}
    if (fault != "disconnect" && fault != "truncated" && fault != "overlong") {
      require(device.recover(), "QT recovery failed");
      require(device.lastResult().error_code == second.error_code,
        "recovery overwrote original error");
      device.start();
      require(acquire().success, "no first recovered scan");
    }
  } else {
    require(second.success, "second valid scan failed: " + second.description);
    for (int i = 0; i < 4; ++i) {
      require(acquire().success, "continuous measurement failed");
    }
    const size_t size = multi ? echoes.ranges.size() : scan.ranges.size();
    require(size == static_cast<size_t>(first.beams), "reused message appended ranges");
    const double minimum = multi ? echoes.angle_min : scan.angle_min;
    const double maximum = multi ? echoes.angle_max : scan.angle_max;
    const double increment = multi ? echoes.angle_increment : scan.angle_increment;
    require(std::abs(minimum + increment * (size - 1) - maximum) < 1e-5, "geometry inconsistent");
    if (multi) {
      require(echoes.ranges.front().echoes.size() == 2, "lost second echo");
      require(echoes.intensities.size() == (intensity ? size : 0), "echo intensities shape");
    } else {
      require(scan.intensities.size() == (intensity ? size : 0), "intensities shape");
      require(scan.header.stamp.sec > 0 && scan.time_increment > 0 && scan.scan_time > 0,
        "invalid time metadata");
    }
  }
  if (fault.find("detailed") == 0) {
    device.stop();
    urg_node::URGStatus status;
    if (fault == "detailed") {
      require(device.getAR00Status(status), "valid AR00 rejected");
      urg_node::UrgDetectionReport report;
      require(device.getDL00Status(report), "valid DL00 rejected");
      require(report.area == 1 && report.distance == 1000 && report.angle == 10, "DL00 parse");
    } else {
      require(!device.getAR00Status(status), "malformed AR00 accepted");
    }
  }
  device.close();
  device.close();
}

rclcpp::NodeOptions nodeOptions(int port, const std::string & name)
{
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(true);
  opts.arguments({"--ros-args", "-r", "__ns:=/" + name});
  opts.parameter_overrides({rclcpp::Parameter("ip_address", "127.0.0.1"),
      rclcpp::Parameter("ip_port", port), rclcpp::Parameter("read_timeout_ms", 100),
      rclcpp::Parameter("connection_timeout_ms", 100),
      rclcpp::Parameter("reconnect_initial_delay_ms", 20),
      rclcpp::Parameter("reconnect_max_delay_ms", 150), rclcpp::Parameter("reconnect_jitter", 0.0),
      rclcpp::Parameter("scan_watchdog_timeout_ms", 150), rclcpp::Parameter("error_limit", 1)});
  return opts;
}

struct ExecutorRunner
{
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 4};
  std::thread thread;
  void start() {thread = std::thread([this] {executor.spin();});}
  ~ExecutorRunner() {executor.cancel(); if (thread.joinable()) {thread.join();}}
};

void nodes(int front_port, int rear_port, bool reconnect)
{
  auto front = std::make_shared<urg_node::UrgNode>(nodeOptions(front_port, "front"));
  auto rear = std::make_shared<urg_node::UrgNode>(nodeOptions(rear_port, "rear"));
  auto helper = std::make_shared<rclcpp::Node>("test_observer");
  std::atomic<int> front_scans{0}, rear_scans{0}, invalid{0};
  auto sub = [&](const std::string & topic, std::atomic<int> & count) {
      return helper->create_subscription<sensor_msgs::msg::LaserScan>(topic, 20,
               [&count, &invalid](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
                 if (scan->ranges.empty() || scan->ranges.front() > 1.01f ||
                 std::abs(scan->angle_min + scan->angle_increment * (scan->ranges.size() - 1) -
            scan->angle_max) > 1e-5) {++invalid;}
                 ++count;
        });
    };
  auto front_sub = sub("/front/scan", front_scans);
  auto rear_sub = sub("/rear/scan", rear_scans);
  std::atomic<int> diagnostics{0};
  std::atomic<int> front_diagnostics{0}, rear_diagnostics{0};
  std::atomic<int> invalid_diagnostics{0};
  auto diagnostic_sub = helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 20, [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
      ++diagnostics;
      for (const auto & status : message->status) {
        if (status.name.find("Hardware Status") == std::string::npos) {continue;}
        if (status.name.find("/front/") != std::string::npos) {++front_diagnostics;}
        if (status.name.find("/rear/") != std::string::npos) {++rear_diagnostics;}
        if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
          const auto state = std::find_if(status.values.begin(), status.values.end(),
          [](const auto & value) {return value.key == "Connection State";});
          if (state == status.values.end() || state->value != "STREAMING") {
            ++invalid_diagnostics;
          }
        }
      }
    });
  auto client = helper->create_client<std_srvs::srv::Trigger>("/front/update_laser_status");
  ExecutorRunner runner;
  runner.executor.add_node(front);
  runner.executor.add_node(rear);
  runner.executor.add_node(helper);
  runner.start();
  const auto deadline = Steady::now() + 3s;
  bool updated = false, queried = false;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture response;
  while (Steady::now() < deadline) {
    const auto state = front->snapshot();
    if (state.scans > 10 && !updated) {
      auto good = front->set_parameters_atomically({rclcpp::Parameter("cluster", 2),
            rclcpp::Parameter("laser_frame_id", "front_laser")});
      require(good.successful, "dynamic configuration rejected");
      require(!front->set_parameters_atomically({rclcpp::Parameter("skip", 10)}).successful,
        "invalid skip accepted");
      require(!front->set_parameters_atomically({rclcpp::Parameter("ip_port", 42)}).successful,
        "static connection change accepted");
      updated = true;
    }
    if (queried && response.valid() && response.wait_for(0ms) == std::future_status::ready &&
      !response.get()->success) {queried = false;}
    if (updated && !queried && state.state == urg_node::ConnectionState::Streaming &&
      client->service_is_ready())
    {
      response =
        client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future;
      queried = true;
    }
    std::this_thread::sleep_for(5ms);
  }
  const auto f = front->snapshot(), r = rear->snapshot();
  require(front_scans > 20 && rear_scans > 60, "independent 40 Hz streams did not recover");
  require(r.actual_frequency > 35 && r.actual_frequency < 45, "healthy 40 Hz stream rate changed");
  require(r.scan_errors == 0 && r.reconnect_attempts == 1, "failed sensor disrupted healthy peer");
  require(invalid == 0, "invalid or corrupted scan published");
  require(f.checksum_errors >= 1, "checksum fault not observed");
  require(reconnect ? f.successful_reconnects >= 2 : f.successful_recoveries >= 1,
    "recovery/reconnect was not validated with a scan");
  require(f.consecutive_errors == 0, "consecutive errors did not reset");
  require(updated && queried && response.valid() &&
    response.wait_for(500ms) == std::future_status::ready,
    "status service did not return");
  require(response.get()->success, "status query failed: " + response.get()->message);
  require(diagnostics > 0, "diagnostics never published");
  require(front_diagnostics > 0 && rear_diagnostics > 0,
    "namespaced sensor diagnostics are missing or collide");
  require(invalid_diagnostics == 0, "diagnostics reported OK without validated streaming");
  runner.executor.remove_node(front);
  const auto before = Steady::now();
  front->shutdown();
  require(Steady::now() - before < 200ms, "worker shutdown hung");
  front.reset();  // Component unload while peer and executor stay alive.
  const int previous = rear_scans;
  std::this_thread::sleep_for(100ms);
  require(rear_scans > previous, "unloading front affected rear");
}

void resources(int port, bool unavailable)
{
  if (unavailable) {
    auto warmup = std::make_shared<urg_node::UrgNode>(nodeOptions(port, "warmup"));
    warmup.reset();
  }
  const auto initial = descriptors();
  const auto initial_threads = threads();
  for (int i = 0; i < 20; ++i) {
    if (unavailable) {
      auto node = std::make_shared<urg_node::UrgNode>(nodeOptions(port, "resource"));
      std::this_thread::sleep_for(15ms);
      require(!node->updateStatus(), "disconnected status request succeeded");
      const auto before = Steady::now();
      node->shutdown();
      require(Steady::now() - before < 200ms,
        "driver worker shutdown during I/O/backoff unbounded");
      node.reset();
    } else {
      bool intensity = false, multi = false;
      bool failed = false;
      try {
        urg_node::URGCWrapper device(urg_node::EthernetConnection{"127.0.0.1", port}, intensity,
          multi, rclcpp::get_logger("test_resources"), false, options(50));
      } catch (const std::exception &) {
        failed = true;
      }
      require(failed, "malformed initialization did not fail");
    }
  }
  require(descriptors() <= initial, "descriptor leak across failed initialization/destruction");
  require(threads() <= initial_threads, "thread leak across failed initialization/destruction");
}

void calibration(int port, bool shutdown)
{
  if (shutdown) {
    auto opts = nodeOptions(port, "calibration");
    auto overrides = opts.parameter_overrides();
    overrides.emplace_back("calibrate_time", true);
    opts.parameter_overrides(overrides);
    auto node = std::make_shared<urg_node::UrgNode>(opts);
    const auto deadline = Steady::now() + 2s;
    while (node->snapshot().state != urg_node::ConnectionState::Calibrating &&
      Steady::now() < deadline) {std::this_thread::sleep_for(1ms);}
    require(node->snapshot().state == urg_node::ConnectionState::Calibrating, "not calibrating");
    const auto before = Steady::now();
    node->shutdown();
    require(Steady::now() - before < 200ms, "calibration cancellation hung");
    node->shutdown();
    return;
  }
  bool intensity = false, multi = false;
  urg_node::URGCWrapper device(urg_node::EthernetConnection{"127.0.0.1", port}, intensity, multi,
    rclcpp::get_logger("test_calibration"), false, options());
  const auto latency = device.computeLatency(2);
  require(std::abs(latency.seconds()) < 0.2, "calibration units or offset invalid");
  require(!device.isStarted(), "calibration left stream active");
  device.start();
  sensor_msgs::msg::LaserScan scan;
  require(device.acquireScan(scan).success, "calibration left protocol unsynchronized");
}

void observe(bool front)
{
  auto observer = std::make_shared<rclcpp::Node>("component_observer");
  int front_scans = 0, rear_scans = 0;
  auto f = observer->create_subscription<sensor_msgs::msg::LaserScan>("/front/scan", 20,
      [&](sensor_msgs::msg::LaserScan::ConstSharedPtr) {++front_scans;});
  auto r = observer->create_subscription<sensor_msgs::msg::LaserScan>("/rear/scan", 20,
      [&](sensor_msgs::msg::LaserScan::ConstSharedPtr) {++rear_scans;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  const auto discovery_deadline = Steady::now() + 5s;
  while ((rear_scans == 0 || (front && front_scans == 0)) && Steady::now() < discovery_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  require(rear_scans > 0 && (!front || front_scans > 0), "loaded components not discovered");
  rear_scans = front_scans = 0;
  const auto deadline = Steady::now() + 2s;
  while (Steady::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  require(rear_scans > 40 && (!front || front_scans > 40), "loaded components did not publish");
}

void simulatedTime(int port)
{
  auto clock_node = std::make_shared<rclcpp::Node>("sim_clock_test",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  auto io = options();
  io.clock = clock_node->get_clock();
  require(io.clock->ros_time_is_active(), "simulated clock not active");
  bool intensity = false, multi = false;
  urg_node::URGCWrapper device(urg_node::EthernetConnection{"127.0.0.1", port}, intensity, multi,
    rclcpp::get_logger("sim_test"), false, io);
  device.start();
  sensor_msgs::msg::LaserScan scan;
  require(device.acquireScan(scan).success, "simulated-time scan failed");
  require(scan.header.stamp.sec == 0 && scan.header.stamp.nanosec < 25000000,
    "wall clock leaked into simulated timestamp");
  bool rejected = false;
  try {
    device.computeLatency(1);
  } catch (const std::runtime_error &) {
    rejected = true;
  }
  require(rejected, "hardware calibration accepted a simulated clock");
}

int main(int argc, char ** argv)
{
  if (argc < 2) {return 2;}
  const std::string mode = argv[1];
  const bool needs_ros = mode == "nodes" || mode == "unavailable" ||
    mode == "shutdown_calibration" || mode == "sim_time" ||
    mode == "observe" || mode == "observe_rear" || mode == "middleware_only";
  if (needs_ros) {rclcpp::init(0, nullptr);}
  int result = 0;
  try {
    require(argc > 1, "test mode required");
    if (mode == "middleware_only") {
      for (int i = 0; i < 10; ++i) {
        auto node = std::make_shared<rclcpp::Node>("middleware_only");
      }
    } else if (mode == "parallel_wrappers") {
      auto a = std::async(std::launch::async, [&] {wrapper(argv[2], 0, "checksum");});
      auto b = std::async(std::launch::async, [&] {wrapper(argv[3], 0, "normal");});
      a.get();
      b.get();
    } else if (mode == "sim_time") {
      simulatedTime(std::stoi(argv[2]));
    } else if (mode == "observe" || mode == "observe_rear") {
      observe(mode == "observe");
    } else if (mode == "unit") {unit();} else if (mode == "wrapper") {
      wrapper(argv[2], std::stoi(argv[3]), argv[4]);
    } else if (mode == "nodes") {
      nodes(std::stoi(argv[2]), std::stoi(argv[3]), std::string(argv[4]) == "reconnect");
    } else if (mode == "calibration" || mode == "shutdown_calibration") {
      calibration(std::stoi(argv[2]), mode == "shutdown_calibration");
    } else if (mode == "resources") {
      resources(std::stoi(argv[2]), false);
    } else if (mode == "unavailable") {resources(std::stoi(argv[2]), true);} else {
      throw std::runtime_error("unknown mode");
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << std::endl; result = 1;
  }
  if (needs_ros) {rclcpp::shutdown();}
  return result;
}
