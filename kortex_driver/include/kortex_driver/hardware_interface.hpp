// Copyright 2021, PickNik Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//----------------------------------------------------------------------
/*!\file
 *
 * \author Marq Rasmussen marq.rasmussen@picknik.ai
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \date    2021-06-15
 *
 */
//----------------------------------------------------------------------
#ifndef KORTEX_DRIVER__HARDWARE_INTERFACE_HPP_
#define KORTEX_DRIVER__HARDWARE_INTERFACE_HPP_

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "kortex_driver/cycle_statistics.hpp"
#include "kortex_driver/visibility_control.h"

#include "BaseClientRpc.h"
#include "BaseCyclicClientRpc.h"
#include "RouterClient.h"
#include "SessionManager.h"
#include "TransportClientTcp.h"
#include "TransportClientUdp.h"

namespace hardware_interface
{
constexpr char HW_IF_TWIST[] = "twist";
constexpr char HW_IF_FAULT[] = "fault";

}  // namespace hardware_interface

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace k_api = Kinova::Api;

namespace kortex_driver
{
enum class StopStartInterface
{
  NONE,
  STOP_POS_VEL,
  STOP_TWIST,
  STOP_GRIPPER,
  STOP_FAULT_CTRL,
  START_POS_VEL,
  START_TWIST,
  START_GRIPPER,
  START_FAULT_CTRL,
};

/// Test command interfaces "kortex_test/<name>". NaN means off.
enum TestCommand : std::size_t
{
  INJECT_ARM_STATE,       // overrides the arm state in the feedback (k_api::Common::ArmState)
  INJECT_ACTUATOR_FAULT,  // overrides fault_bank_a of the first actuator
  INJECT_BASE_FAULT,      // overrides fault_bank_a of the base
  INJECT_UDP_EXCEPTION,   // next N cyclic (UDP) frames are not sent; armed when the value changes
  INJECT_UDP_DELAY_US,    // busy wait before the next UDP_DELAY_FRAMES cyclic (UDP) frames;
                          // armed when the value changes
  INJECT_TCP_EXCEPTION,   // next N TCP calls throw; armed when the value changes
  INJECT_PREPARE_ERROR,   // prepare_command_mode_switch returns ERROR when > 0
  RESET_STATS,            // a change of the value sets the statistics states to 0
  TEST_COMMAND_COUNT
};

/// Test state interfaces "kortex_test/<name>".
enum TestState : std::size_t
{
  CYCLE_COUNT,        // number of read() calls
  WRITE_BRANCH,       // WriteBranch taken by the last write()
  ARM_STATE,          // arm state in the feedback, after injection
  SERVOING_MODE,      // servoing mode the driver uses (k_api::Base::ServoingMode)
  FEEDBACK_AGE,       // frames sent since the newest reply, in cycles
  CAUGHT_EXCEPTIONS,  // exceptions caught and not reported to the controller manager
  INJECT_CYCLE,       // cycle in which the last change of a test command was seen
  REACT_CYCLE,        // first cycle after INJECT_CYCLE with a new write branch or caught exception
  // Statistics since the last RESET_STATS, for long runs
  MAX_FEEDBACK_AGE,        // largest FEEDBACK_AGE
  LATE_REPLY_CYCLES,       // cycles with FEEDBACK_AGE > 0
  LATE_REPLIES,            // replies that came one or more cycles late
  MAX_REPLY_DELAY_CYCLES,  // largest delay of a late reply, in cycles
  LOST_REPLIES,            // frames without a reply (one too high while a frame is on its way)
  MAX_READ_US,             // longest read()
  MAX_WRITE_US,            // longest write()
  MAX_PERIOD_US,           // longest time between the starts of two read() calls
  OVERRUN_CYCLES,          // periods longer than 1.5 hardware periods
  FAULT_CYCLES,            // write() calls in the IN_FAULT or UNSUPPORTED_STATE branch
  TEST_STATE_COUNT
};

/// Branches of write(), reported in the WRITE_BRANCH test state.
enum class WriteBranch : std::uint8_t
{
  NONE = 0,
  // 1 was BLOCK_WRITE, removed with the blocking mode switch
  TWIST = 2,
  SINGLE_LEVEL_IDLE = 3,
  JOINT = 4,
  LOW_LEVEL_IDLE = 5,
  UNSUPPORTED_STATE = 6,
  IN_FAULT = 7,
  FAULT_RESET = 8,        // the worker resets the faults: write() sends only feedback requests
  GRIPPER_ONLY = 9,       // low level, no joint controller: hold frame with the gripper command
  FAULT_DEACTIVATE = 10,  // robot fault: write() returns DEACTIVATE
};

class KortexMultiInterfaceHardware : public hardware_interface::SystemInterface
{
public:
  KortexMultiInterfaceHardware();
  ~KortexMultiInterfaceHardware() override;

  RCLCPP_SHARED_PTR_DEFINITIONS(KortexMultiInterfaceHardware);

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) final;

  KORTEX_DRIVER_PUBLIC
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() final;

  KORTEX_DRIVER_PUBLIC
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_command_interface_descriptions() final;

  KORTEX_DRIVER_PUBLIC
  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) final;
  KORTEX_DRIVER_PUBLIC
  return_type perform_command_mode_switch(
    const std::vector<std::string> & /*start_interfaces*/,
    const std::vector<std::string> & /*stop_interfaces*/) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) final;

  KORTEX_DRIVER_PUBLIC
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) final;

  KORTEX_DRIVER_PUBLIC
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) final;

private:
  // connection data from the hardware parameters
  std::string robot_ip_;
  int port_ = 0;
  int port_realtime_ = 0;
  k_api::Session::CreateSessionInfo create_session_info_;
  bool connected_ = false;

  // Kortex API objects of one connection. A TransportClientTcp cannot connect a second time, so
  // on_configure() creates new objects for each connection. Members are destroyed in reverse order.
  struct KortexConnection
  {
    KortexConnection();

    k_api::TransportClientTcp transport_tcp;
    k_api::RouterClient router_tcp;
    k_api::SessionManager session_manager;
    k_api::TransportClientUdp transport_udp;
    k_api::RouterClient router_udp;
    k_api::SessionManager session_manager_udp;
    k_api::Base::BaseClient base;
    k_api::BaseCyclic::BaseCyclicClient base_cyclic;
  };
  std::unique_ptr<KortexConnection> kortex_;

  // twist temporary command
  Kinova::Api::Base::Twist * k_api_twist_;
  k_api::Base::TwistCommand k_api_twist_command_;

  // Control of the robot arm itself
  k_api::BaseCyclic::Command base_command_;
  std::size_t actuator_count_;
  // Newest reply of the robot. The reply callback writes it in read().
  k_api::BaseCyclic::Feedback feedback_;
  // Sequence number of the last frame sent, and of the reply in feedback_
  std::uint64_t sent_seq_ = 0;
  std::uint64_t newest_seq_ = 0;
  // Number of replies received. read() stops reading when a call brings no new reply.
  std::uint64_t replies_ = 0;
  // read() returns ERROR when more frames than this are sent without a reply
  std::uint64_t max_feedback_age_cycles_ = 10;
  // SCHED_FIFO priority (0: no change) and CPU cores (empty: no change) of the Kortex threads
  int kortex_threads_priority_ = 0;
  std::vector<int> kortex_threads_cpus_;
  // Maximum calls of processReceive() in one read()
  static constexpr int MAX_REPLIES_PER_READ = 8;
  // Frames delayed by one INJECT_UDP_DELAY_US command (1 s at 1 kHz). The limit ends the
  // overload also when the test controller cannot clear the command any more.
  static constexpr int UDP_DELAY_FRAMES = 1000;
  // True when active: write() sends the frames. When inactive, read() requests the feedback.
  std::atomic<bool> active_ = false;

  // Worker thread for the TCP calls that must not run in the real-time loop. The callers set
  // request bits; the worker makes the calls.
  enum WorkerRequest : std::uint32_t
  {
    LEAVE_LOW_LEVEL = 1u << 0,
    DISCONNECT = 1u << 1,
    FAULT_RESET = 1u << 2,
    SEND_GRIPPER = 1u << 3,
  };
  static constexpr std::chrono::milliseconds WORKER_POLL_PERIOD{10};
  static constexpr std::chrono::seconds WORKER_WAIT_TIMEOUT{10};
  std::thread worker_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  std::atomic<std::uint32_t> worker_requests_ = 0;
  bool worker_busy_ = false;  // Guarded by worker_mutex_
  bool worker_stop_ = false;  // Guarded by worker_mutex_
  // Fault reset in the worker: servoing mode to restore, and the result (NaN while it runs)
  std::atomic<k_api::Base::ServoingMode> fault_reset_mode_ =
    k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
  std::atomic<double> fault_reset_result_ = NO_CMD;
  bool fault_reset_running_ = false;  // Real-time loop only
  // Single-level gripper target for the worker, finger value from 0 to 1
  std::atomic<double> gripper_target_ = NO_CMD;
  double gripper_target_sent_ = NO_CMD;  // Worker only
  std::vector<double> arm_commands_positions_;
  std::vector<double> arm_commands_velocities_;
  std::vector<double> arm_commands_efforts_;
  std::vector<double> arm_positions_;
  std::vector<double> arm_velocities_;
  std::vector<double> arm_efforts_;

  // twist command interfaces
  std::vector<double> twist_commands_;

  // Gripper
  k_api::GripperCyclic::MotorCommand * gripper_motor_command_;
  double gripper_command_position_ = 0.0;
  double gripper_command_max_velocity_ = 0.0;
  double gripper_command_max_force_ = 0.0;
  double gripper_position_ = 0.0;
  double gripper_velocity_ = 0.0;
  // The gripper position changes about every 13 ms, in steps of about 0.0036 rad. The velocity
  // is the position change divided by the time since the last change.
  double gripper_time_since_change_ = 0.0;
  // Velocity 0 after this time without a position change. At the slowest gripper speed
  // (20 mm/s in the Robotiq 2F-85 data sheet) the position changes about every 20 ms.
  static constexpr double GRIPPER_STOPPED_TIMEOUT = 0.1;  // s
  double gripper_force_command_ = 0.0;
  double gripper_speed_command_ = 0.0;

  rclcpp::Time controller_switch_time_;
  // Read in prepare_command_mode_switch(), written in the RT loop
  std::atomic<k_api::Base::ServoingMode> arm_mode_ =
    k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;

  // Enum defining at which control level we are
  // Dumb way of maintaining the command_interface type per joint.
  enum class integration_lvl_t : std::uint8_t
  {
    UNDEFINED = 0,
    POSITION = 1,
    VELOCITY = 2,
    EFFORT = 3
  };

  std::vector<integration_lvl_t> arm_joints_control_level_;

  // changing active controller on the hardware
  k_api::Base::ServoingModeInformation servoing_mode_hw_;
  // what controller is running
  bool joint_based_controller_running_;
  bool twist_controller_running_;
  bool gripper_controller_running_;
  bool fault_controller_running_;
  // switching auxiliary vars
  // keeping track of which controller is active so appropriate control mode can be adjusted
  // controller manager sends array of interfaces that should be stopped/started and this is the
  // way to internally collect information on which controller should be stopped and started
  // (different controllers claim different interfaces)
  std::vector<StopStartInterface> stop_modes_;
  std::vector<StopStartInterface> start_modes_;
  // switching auxiliary booleans
  bool stop_joint_based_controller_;
  bool stop_twist_controller_;
  bool stop_gripper_controller_;
  bool stop_fault_controller_;
  bool start_joint_based_controller_;
  bool start_twist_controller_;
  bool start_gripper_controller_;
  bool start_fault_controller_;
  // The CM can call perform_command_mode_switch() beside read() and write(), so perform sets
  // these bits and read() applies them in the RT loop
  enum SwitchRequest : std::uint32_t
  {
    STOP_JOINT = 1u << 0,
    STOP_TWIST = 1u << 1,
    STOP_GRIPPER = 1u << 2,
    STOP_FAULT = 1u << 3,
    START_JOINT = 1u << 4,
    START_TWIST = 1u << 5,
    START_GRIPPER = 1u << 6,
    START_FAULT = 1u << 7,
  };
  std::atomic<std::uint32_t> switch_requests_ = 0;
  void applySwitch(std::uint32_t requests);

  // gripper stuff
  std::string gripper_joint_name_;
  bool use_internal_bus_gripper_comm_;

  // temp variables to use in update loop
  float cmd_degrees_tmp_;
  float cmd_vel_tmp_;
  int num_turns_tmp_ = 0;

  // fault control
  double reset_fault_cmd_;
  double reset_fault_async_success_;
  double in_fault_;
  // Robot fault in the last feedback: write() deactivates the hardware
  bool robot_fault_ = false;

  // Name of each state interface and the member that holds its value
  std::vector<std::pair<std::string, double *>> state_values_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_handles_;
  // Name of each command interface and the member that holds its value
  std::vector<std::pair<std::string, double *>> command_values_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_handles_;
  hardware_interface::CommandInterface::SharedPtr reset_fault_cmd_handle_;
  hardware_interface::CommandInterface::SharedPtr reset_fault_async_success_handle_;
  static constexpr double NO_CMD = std::numeric_limits<double>::quiet_NaN();

  // Send a cyclic frame and return at once. read() of the next cycle takes the reply.
  void sendCyclicCommand();
  void requestCyclicFeedback();
  std::function<void(const k_api::Error &, const k_api::BaseCyclic::Feedback &)> replyCallback(
    std::uint64_t seq);

  void sendTwistCommand();
  void incrementId();
  void sendJointCommands();
  void sendHoldCommand();
  void prepareCommands();
  void sendGripperCommand(
    k_api::Base::ServoingMode arm_mode, double position, double velocity, double force);

  void readGripperState(double period);
  void writeStateInterfaces();
  void readCommandInterfaces();
  void writeCommandInterfaces();

  void checkFirmwareVersion();
  void setSingleLevelServoing();
  // Create the Kortex objects, connect and prepare the robot. Throws on a failed Kortex call.
  CallbackReturn connect();
  // Close the sessions and the transports, then destroy the Kortex objects
  void disconnect();
  // Run a blocking call on the UDP connection. Not for the real-time loop.
  void callWithUdpReceive(const std::function<void()> & call);
  // Give requests to the worker. Real-time safe.
  void requestWorker(std::uint32_t requests);
  // Wait until the worker has done all requests. Not for the real-time loop.
  bool waitForWorker();
  void runWorker();
  // Clear the robot faults and wait until the feedback shows none. Not for the real-time loop.
  bool clearFaults();
  // Worker jobs
  void resetFault(k_api::Base::ServoingMode servoing_mode);
  void sendGripperTarget();

  // Test interfaces for fault injection and diagnostics, exported only when the hardware
  // parameter "use_test_interfaces" is true. They are not in the URDF: exported as unlisted.
  bool use_test_interfaces_ = false;
  std::array<double, TEST_COMMAND_COUNT> test_commands_;
  std::array<double, TEST_COMMAND_COUNT> test_commands_last_;
  std::array<double, TEST_STATE_COUNT> test_states_;
  int remaining_udp_exceptions_ = 0;                  // Real-time loop only
  int remaining_udp_delay_frames_ = 0;                // Real-time loop only
  std::atomic<int> remaining_tcp_exceptions_ = 0;     // TCP calls also run in the worker
  std::atomic<std::uint64_t> caught_exceptions_ = 0;  // Counted in the RT loop and the worker
  WriteBranch branch_at_injection_ = WriteBranch::NONE;
  double caught_exceptions_at_injection_ = 0.0;
  // Statistics: counter values at the last reset, start of the last read(), overrun limit
  std::uint64_t stats_sent_seq_ = 0;
  std::uint64_t stats_replies_ = 0;
  std::chrono::steady_clock::time_point last_read_start_{};
  double overrun_period_us_ = 1500.0;

  // Cycle times and reply counters, logged by the worker in time windows. Hardware parameters
  // "statistics_log_period_s" (0: off) and "statistics_cycle_limit_us".
  CycleStatistics cycle_stats_;

  /// read() and write() without the statistics
  return_type readFromRobot(double period);
  return_type writeToRobot();
  /// Set the statistics states to 0.
  void resetStats();
  /// Update the duration and period statistics of the test interfaces after read().
  void updateReadStats(
    std::chrono::steady_clock::time_point start, std::chrono::steady_clock::time_point end);

  /// Switch off all injections of the real-time loop. The TCP exception counter stays: it
  /// ends by itself, and an injected TCP failure of on_deactivate runs later in the worker.
  void clearTestInjections();
  /// Detect changed test commands and override the feedback with the injected values.
  void applyTestInjection();
  /// Busy wait or throw before a cyclic (UDP) frame, if injected.
  void injectUdpFault();
  /// Throw before a TCP call, if injected.
  void injectTcpFault();
  void setWriteBranch(WriteBranch branch);
  /// Set REACT_CYCLE when the write branch or the caught exceptions changed after an injection.
  void checkTestReaction();
};

}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__HARDWARE_INTERFACE_HPP_
