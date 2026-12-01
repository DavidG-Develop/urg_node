/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

#include <charconv>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "urg_node/urg_c_wrapper.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 3) {
    std::fprintf(stderr, "usage: getID /dev/ttyACM? [quiet] or getID IP:PORT [quiet]\n");
    return 1;
  }
  const bool verbose = argc == 2;
  const std::string endpoint = argv[1];
  const auto colon = endpoint.find(':');
  int port = 10940;
  if (colon != std::string::npos) {
    const auto parsed = std::from_chars(endpoint.data() + colon + 1,
      endpoint.data() + endpoint.size(), port);
    if (parsed.ec != std::errc() || parsed.ptr != endpoint.data() + endpoint.size() ||
      port < 1 || port > 65535 || colon == 0)
    {
      std::fprintf(stderr, "Invalid IPv4:port endpoint\n");
      return 1;
    }
  }
  for (int retry = 0; retry < 10; ++retry) {
    try {
      bool intensity = false, multi = false;
      std::unique_ptr<urg_node::URGCWrapper> device;
      if (colon == std::string::npos) {
        device = std::make_unique<urg_node::URGCWrapper>(
          urg_node::SerialConnection{endpoint, 115200}, intensity, multi);
      } else {
        device = std::make_unique<urg_node::URGCWrapper>(
          urg_node::EthernetConnection{endpoint.substr(0, colon), port}, intensity, multi);
      }
      if (verbose) {std::printf("Device at %s has ID ", endpoint.c_str());}
      std::printf("%s\n", device->getDeviceID().c_str());
      return 0;
    } catch (const std::exception & error) {
      if (verbose) {std::fprintf(stderr, "getID: %s\n", error.what());}
    }
    if (retry < 9) {std::this_thread::sleep_for(std::chrono::seconds(1));}
  }
  return 1;
}
