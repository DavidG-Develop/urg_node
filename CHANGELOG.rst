^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package urg_node
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.2.0 prototype (WIP)
---------------------
* Add opt-in ``debug_connection`` logging for Ethernet/serial open results and
  durations, measurement lifecycle, acquisition failures and the first valid
  scan. Includes the work introduced by ``try debug connection`` and retains the
  parameter, disabled by default, in both existing YAML configurations.
* Replace competing device threads with one joined worker per instance, explicit
  connection states and synchronized diagnostic/configuration snapshots. ROS
  callbacks queue requests; they never access or destroy an active connection.
* Preserve original URG error codes and transport details. Reject corrupted scans,
  perform bounded verified QT/restart recovery, and require valid measurements
  before declaring streaming healthy. Discard failed connections and retry with
  capped exponential backoff and jitter; only stable streaming resets backoff.
* Make wrapper construction and teardown exception-safe with RAII and transport
  abort independent of stop acknowledgements. Interrupt I/O/backoff on shutdown;
  join the worker and contain exceptions during component unload.
* Separate consecutive errors from cumulative checksum, timeout, protocol,
  recovery and reconnect counters. Reset consecutive errors after valid scans.
  Add a watchdog based on validated scans and steady-clock frequency/age tracking.
* Use cached metadata for diagnostics. Serialize status-service stop/query/restart
  requests through the worker; reject disconnected, recovering and busy requests.
  Qualify diagnostic task names with namespaces to prevent one sensor masking
  another, and report ERROR during startup until streaming is validated.
* Validate and apply committed runtime changes to frame, angles, cluster, skip,
  latency and error_limit. Reject unsupported runtime changes explicitly.
  error_limit now applies to consecutive boundary-aligned timeouts; checksum,
  protocol and connection errors can trigger immediate recovery.
* Add connection_timeout_ms, read_timeout_ms, reconnect_initial_delay_ms,
  reconnect_max_delay_ms, reconnect_backoff_multiplier, reconnect_jitter,
  reconnect_stable_time_ms, max_recovery_attempts, scan_watchdog_timeout_ms and
  log_throttle_ms. Acquisition allows at least two expected scan periods;
  cancellation remains independent of that budget.
* Validate all four measurement modes, beam/intensity/echo bounds and geometry.
  Repair reused multi-echo messages and detailed AR00/DL00 framing/CRC parsing.
  Correct calibration units and timestamp wrap/order checks; use ROS time for
  messages and steady time for deadlines and health.
* Preserve standalone/component, serial/Ethernet and scan IPC support. Add a
  two-UST-10LX component_container_mt launch with independent front/rear frames,
  namespaces and the 192.168.55.10/11 endpoints. Repair existing launch APIs,
  getID cleanup/endpoint validation and Python 3 IP-configuration I/O.
* Move URG C repairs into DavidG-Develop/urg_c, tracked on ros2-devel in
  additional_repos.repos. Restore the normal find_package/ament shared dependency
  and remove the embedded library build. SONAME 2 changes the public C ABI:
  rebuild all consumers against the fork; do not mix unrebuilt original-ABI
  components in the same process. Commit/publish and pin the fork for deployment.
* Add real SCIP TCP/PTY fault injection, a separate optional unpatched-library
  regression (URG_BASELINE_PREFIX), two-instance concurrency, resource and
  component-unload tests, plus separate URG_SANITIZERS builds. Normal and TSan
  shared-dependency suites pass. Full ASan/UBSan/LeakSanitizer component teardown
  is NOT clean: ROS/RMW/typesupport allocations are reported, also reproduced
  with an independent ROS publisher containing no URG code. No suppression is
  applied; standalone instrumented connection/protocol/resource cases pass.
  TSan uses Fast DDS; earlier reports in prebuilt Cyclone/ROS libraries remain
  unclassified, and the system ROS/DDS libraries are not fully instrumented.
* Validate two physical UST-10LX sensors near 40 Hz, distance/intensity modes,
  1009-beam cropping, status queries, cluster changes and component reloads.
  Controlled rear checksum corruption recovers in about 140 ms and a controlled
  TCP close reconnects in about 690 ms while the direct front remains near 40 Hz.
  A subsequent shared-dependency hardware smoke test also passes both sensors
  and four reload cycles. No test processes remain running.
* Prototype limitations: spontaneous checksum origin and power-cycle-required
  firmware refusal remain unverified. Extended soak, real cable/power failures,
  calibrated acquisition timing, serial hardware and additional model/firmware
  combinations still require validation. Host cleanup cannot recover firmware
  that no longer accepts communication.

1.1.2 (2025-05-23)
------------------
* README syntax updates (`#112 <https://github.com/ros-drivers/urg_node/issues/112>`_)
  Updates to ROS 2 syntax and minor rewording. I also moved RViz to the
  visualization section.
  Fixes `#79 <https://github.com/ros-drivers/urg_node/issues/79>`_
* Prevent diagnostics segfault by accessing empty urg\_ pointer (`#107 <https://github.com/ros-drivers/urg_node/issues/107>`_)
  This PR prevents a potential segfault in the populateDiagnostics
  function, when the driver disconnects the urg\_ pointer is reset. If the
  diagnostics function is in the middle of execution (it runs in a
  separate thread) at the time it will try to call a function on an empty
  pointer. This happened more frequently before
  [PR-102](https://github.com/ros-drivers/urg_node/pull/102) but it still
  could potentially happen.
  The populateDiagnostics function is accessing urg\_ for things that are
  static or it already has access to via local variables so I've just
  refactored the function so it only accesses urg\_ to check if it exists.
* Fixed signed to unsigned conversion error in sendCommand (`#105 <https://github.com/ros-drivers/urg_node/issues/105>`_)
  Fixes a bug in the
  [sendCommand](https://github.com/ros-drivers/urg_node/blob/1166ab25aab1d085183f7f6de42d3bf562c127a7/src/urg_c_wrapper.cpp#L328)
  function, socket read returns a sstize_t which was being converted to an
  unsigned (size_t).
  If a read error occurs it will return -1 which is converted to SIZE_MAX
  (18446744073709551615 on our machines) and then added to the
  total_read_len which wraps around to same value it had already (so the
  loop termination condition is never reached) and also fools the error if
  statement because it's greater than 0.
* Empty return value from sendCommand causes a crash (`#104 <https://github.com/ros-drivers/urg_node/issues/104>`_)
  A quick bug fix, I found that an error in the
  [sendCommand](https://github.com/ros-drivers/urg_node/blob/1166ab25aab1d085183f7f6de42d3bf562c127a7/src/urg_c_wrapper.cpp#L328)
  function in urg_c_wrapper returns an empty string. However none of the
  callers are checking for an empty string so this results in an unhandled
  std::out_of_range exception:
  ```
  [urg_node_driver-25] [ERROR 1679511084.962595117] [urg_node_front_left_node]: Buffer creation bounds exceeded, shouldn't allocate: 4294967291 bytes (sendCommand() at /root/v2.0.6/src/urg_node/src/urg_c_wrapper.cpp:597)
  [urg_node_driver-25] terminate called after throwing an instance of 'std::out_of_range'
  [urg_node_driver-25]   what():  basic_string::erase: __pos (which is 18446744073709551615) > this->size() (which is 0)
  [ERROR] [urg_node_driver-25]: process has died [pid 42882, exit code -6, cmd '/
  ```
  This PR just adds an empty string check in the two callers to prevent
  the crash. There are probably not many people using the detailed status
  but we're using it on the UAM-05LP-T301 to get the error codes so very
  useful to get this fixed.
* Contributors: Matthew Foran, Richard Williams

1.1.1 (2023-03-18)
------------------
* add branch information
* add license file, same as ROS1
* increased delay in diagnostics thread to slow down publish rate (`#102 <https://github.com/ros-drivers/urg_node/issues/102>`_)
  This is just a quick PR to increase the thread sleep in the diagnostics thread. Currently the diagnostics status is updated at ~96hz. Which is way too fast and really messes with the Frequency Status Monitor which jumps between too low and too high
* Added URDF for UST10. (`#103 <https://github.com/ros-drivers/urg_node/issues/103>`_)
* Contributors: Michael Ferguson, Richard, Tony Baltovski

1.1.0 (2021-03-31)
------------------
* Merge pull request `#86 <https://github.com/ros-drivers/urg_node/issues/86>`_ from ros-drivers/clalancette/galactic-fixes
  Fixes for ROS 2 Galactic
* Don't error out on unknown parameter names.
  In general, parameter callbacks should not error out on unknown
  parameter names.  That's because a) the callbacks may be
  chained, and b) there may be internal parameters that are used.
  Just ignore anything we don't know about.
* Switch to PRIu32 for printing a uint32_t.
  This just ensures that it works on all platforms, and
  removes a warning on Galactic.
* Fix rclcpp::Duration construction.
  As of Galactic, initializing an rclcpp::Duration with just
  a number is deprecated.  We now have to explicitly tell it
  the units of the number, generally done through std::chrono.
* Remove unused reconfigure method.
* Contributors: Chris Lalancette, Michael Ferguson

1.0.3 (2021-03-31)
------------------
* Use Python 3 specifically in helper script (`#85 <https://github.com/ros-drivers/urg_node/issues/85>`_)
  ROS 2 only targets Python 3. Making the shebang specific will ensure it
  isn't accidentally executed using the Python 2 interpreter.
* travis-ci doesn't work
  But ros build farm is giving us coverage
* depend only on parts of boost needed by the package (`#75 <https://github.com/ros-drivers/urg_node/issues/75>`_)
* Contributors: Michael Ferguson, Mikael Arguedas, Scott K Logan

1.0.2 (2020-07-12)
------------------
* uncrustify for f/r (`#74 <https://github.com/ros-drivers/urg_node/issues/74>`_)
* fix deprecation warning (`#69 <https://github.com/ros-drivers/urg_node/issues/69>`_)
* Contributors: Michael Ferguson

1.0.1 (2020-06-10)
------------------
* node name is now urg_node_driver (`#70 <https://github.com/ros-drivers/urg_node/issues/70>`_)
  The node was renamed as part of the composable refactor
  At runtime, it still defaults to urg_node as the graph
  name
* call run in a thread, fixes `#66 <https://github.com/ros-drivers/urg_node/issues/66>`_ (`#71 <https://github.com/ros-drivers/urg_node/issues/71>`_)
* add myself as maintainer for ros2 (`#73 <https://github.com/ros-drivers/urg_node/issues/73>`_)
* Contributors: Michael Ferguson

1.0.0 (2020-03-24)
------------------
* migrate ros2 devel (`#50 <https://github.com/ros-drivers/urg_node/issues/50>`_)
* Merge pull request `#42 <https://github.com/ros-drivers/urg_node/issues/42>`_ from BadgerTechnologies/detect-time-warp-and-reset
* synchronize_time: reset when clock is warped
* Merge pull request `#41 <https://github.com/ros-drivers/urg_node/issues/41>`_ from BadgerTechnologies/synchronize-time
* synchronize system clock to hardware time
* Add Travis config.
* Fixed linter errors.
* Contributors: Aarush Gupta, aswinthomas, Brett, C. Andy Martin, Chris Lalancette, Gu Chao Jie, Karsten Knese, Marc-Antoine Testier, Tony Baltovski, Zoe

0.1.11 (2017-10-17)
-------------------
* Add support for URG-04LX in SCIP 1.1 mode
  The urg_node does not support SCIP 1.1. The Hokuyo URG-04LX supports both
  SCIP 1.1 and SCIP 2.0, but needs to be switched to SCIP 2.0 at every startup
  in its default configuration. For this purpose the function
  URGCWrapper::setToSCIP2() was added.
  A URG-04LX in SCIP 1.1 mode used to lead to an exception being thrown in
  URGCwrapper::initialize. Now, before throwing the exception an attempt to
  switch the sensor to SCIP 2.0 is made.
* Fixed comments in launch file and added roslaunch.
* Add flag to prevent updating of detailed status.
  If using a model that does not support AR00 command, hide it
  behind a rosparam.
* Add safety stop heading and distance values (`#28 <https://github.com/ros-drivers/urg_node/issues/28>`_)
  Added to the laser status field the last report of a safety
  stop of distance and angle reported. If this fails or is unavailable
  it will just report 0.
* Updating depend and roslint.
  Fixing some roslint error after moving a header name.
  Additionally fixing the gencfg to be on the lib and not the node.
* Adding missing std_srvs depend.
  Adding missing std_srvs depend to package.xml and CMakelists.txt
* Move urg_node to be a library.
  Moving urg_node to urg_node_driver as a library.
  This allows for other nodes to include this as an object instead
  of spawning another separate process.
* Add getAR00 status command.
  Added ability to pull the status of the lidar AR00 status command.
  This then publishes a latched topic with the current status of the
  lidar's error code and lockout status.
* Update urg_node to be a self contained class
  Updating urg node to be a self contained class. This allows
  for it to be imported in other nodes.
* Roslint
* Contributors: Benjamin Scholz, Mike O'Driscoll, Tony Baltovski

0.1.10 (2017-03-21)
-------------------
* Updated maintainer.
* Error handling for connection failures
* Created urg_lidar.launch
* Installed getID
* Contributors: Eric Tappan, Jeff Schmidt, Kei Okada, Tony Baltovski

0.1.9 (2014-08-13)
------------------
* Merge pull request `#7 <https://github.com/ros-drivers/urg_node/issues/7>`_ from mikeferguson/indigo-devel
  add a script to set the IP address of an URG laser
* Updated diagnostics to support configurable parameters.
* add a script to set the IP address of an URG laser
* Contributors: Chad Rockey, Michael Ferguson

0.1.8 (2014-06-16)
------------------
* Merge pull request `#6 <https://github.com/ros-drivers/urg_node/issues/6>`_ from mikeferguson/indigo-devel
  Add default device status on UST-20LX
* Add default device status on UST-20LX
* Contributors: Chad Rockey, Michael Ferguson

0.1.7 (2014-04-21)
------------------
* Added more robust plug/unplug reconnect behavior.
* Added more robustness and the ability to continually reloop and reconnect until node is shutdown.
* Fix initialization crash.
* Install fix for Android.
* Missed a willowgarage email.
* Contributors: Chad Rockey

0.1.6 (2013-10-24)
------------------
* Added getID executable for udev users.

0.1.5 (2013-08-22)
------------------
* Missing diagnostic_updater depend

0.1.4 (2013-08-22)
------------------
* Merge pull request `#2 <https://github.com/ros-drivers/urg_node/issues/2>`_ from mitll-ros-pkg/diagnostics
  Added diagnostics to the URG Node.
* Added diagnostics to the URG Node.

0.1.3 (2013-08-21)
------------------
* No more Willow Garage email.

0.1.2 (2013-03-14)
------------------
* Be more tolerant of connection dropouts and try to reconnect.
* Fixed poor initilization causing uncertain output.
* Updated consts

0.1.1 (2013-03-04)
------------------
* Only advertise for single or multiecho, not both.
* Generalized multi echo grab function
* Updated to use laser_proc to automatically publish compatibility messages.
* Optimize the fill multi echo laserscan message to use reserve instead of resize wherever possible.

0.1.0 (2013-03-03)
------------------
* Added install rules.
* Renamed package to urg_node.
* Updated to use better timestamping.
* Updated to use urg_c name for library.
* Added information functions for future diagnostics.
* Added experimental timestamp synchronization.  Fixed segfault for multiecho intensity.
* Fixed skip being cluster.  Added skip functionallity.
* Connected dynamic reconfigure, including angle limit requests.
* Added ability to publish both single and multi echo scans.
* Added dynamic reconfigure; can update reconfigure limits
* Initial commit.  Connecting to both ethernet and serial devices.
* Initial commit
