#include <chrono>
#include <iostream>
#include <string>
#include <vector>

#include "urg_c/urg_errno.h"
#include "urg_c/urg_sensor.h"
#include "urg_c/urg_utils.h"

// This executable links only the system, unpatched library, never the driver.
int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  urg_t device{};
  int result = urg_open(&device, URG_ETHERNET, "127.0.0.1", std::stoi(argv[1]));
  if (result < 0) {return 3;}
  urg_set_timeout_msec(&device, 100);
  std::vector<long> distance(urg_max_data_size(&device) * URG_MAX_ECHO);  // NOLINT(runtime/int)
  urg_start_measurement(&device, URG_DISTANCE, 0, 0);
  const int first = urg_get_distance(&device, distance.data(), nullptr, nullptr);
  const int second = urg_get_distance(&device, distance.data(), nullptr, nullptr);
  const int third = urg_get_distance(&device, distance.data(), nullptr, nullptr);
  const int stop = urg_stop_measurement(&device);
  const bool stopped = device.is_sending == 0;
  urg_close(&device);
  result = urg_open(&device, URG_ETHERNET, "127.0.0.1", std::stoi(argv[1]));
  if (result >= 0) {urg_close(&device);}
  std::cout << first << " " << second << " " << third << " " << stop << " " << result << std::endl;
  return first == 1009 && second == URG_CHECKSUM_ERROR && third == URG_NO_RESPONSE &&
         stop == URG_NO_RESPONSE && stopped && result == URG_ETHERNET_OPEN_ERROR ? 0 : 1;
}
