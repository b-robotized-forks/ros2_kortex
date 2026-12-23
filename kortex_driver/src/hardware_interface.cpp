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

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "kortex_driver/hardware_interface.hpp"
#include "kortex_driver/kortex_math_util.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_helpers.hpp"

namespace
{
// Sets the SCHED_FIFO priority, the CPU cores and the name of the current thread, and restores the
// old values on destruction. A new thread copies these settings from the thread that creates it.
class ScopedThreadSettings
{
public:
  ScopedThreadSettings(
    const rclcpp::Logger & logger, int priority, const std::vector<int> & cpus,
    const std::string & name)
  : thread_(pthread_self())
  {
    pthread_getschedparam(thread_, &policy_, &param_);
    cpu_set_t cpu_set;
    CPU_ZERO(&cpu_set);
    if (pthread_getaffinity_np(thread_, sizeof(cpu_set), &cpu_set) == 0)
    {
      for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu)
      {
        if (CPU_ISSET(cpu, &cpu_set))
        {
          cpus_.push_back(cpu);
        }
      }
    }
    char old_name[16] = {};
    if (pthread_getname_np(thread_, old_name, sizeof(old_name)) == 0)
    {
      name_ = old_name;
    }

    if (priority > 0 && !realtime_tools::configure_sched_fifo(priority))
    {
      RCLCPP_WARN(
        logger, "Could not set the SCHED_FIFO priority %d: the Kortex threads run without it.",
        priority);
    }
    if (!cpus.empty())
    {
      const auto [ok, message] = realtime_tools::set_current_thread_affinity(cpus);
      if (!ok)
      {
        RCLCPP_WARN(
          logger, "Could not set the CPU cores of the Kortex threads: %s", message.c_str());
      }
    }
    realtime_tools::set_current_thread_name(name);
  }

  ~ScopedThreadSettings()
  {
    pthread_setschedparam(thread_, policy_, &param_);
    if (!cpus_.empty())
    {
      realtime_tools::set_current_thread_affinity(cpus_);
    }
    if (!name_.empty())
    {
      realtime_tools::set_current_thread_name(name_);
    }
  }

  ScopedThreadSettings(const ScopedThreadSettings &) = delete;
  ScopedThreadSettings & operator=(const ScopedThreadSettings &) = delete;

private:
  pthread_t thread_;
  int policy_ = SCHED_OTHER;
  sched_param param_{};
  std::vector<int> cpus_;
  std::string name_;
};

// Descriptions of the interfaces that the URDF does not list
std::vector<hardware_interface::InterfaceDescription> unlisted_descriptions(
  const std::vector<std::pair<std::string, double *>> & values,
  const std::unordered_map<std::string, hardware_interface::InterfaceDescription> & listed)
{
  std::vector<hardware_interface::InterfaceDescription> descriptions;
  for (const auto & [name, value] : values)
  {
    if (listed.count(name) != 0)
    {
      continue;
    }
    const auto separator = name.rfind('/');
    hardware_interface::InterfaceInfo interface_info;
    interface_info.name = name.substr(separator + 1);
    descriptions.emplace_back(name.substr(0, separator), interface_info);
  }
  return descriptions;
}

constexpr char TEST_PREFIX[] = "kortex_test";
constexpr std::array<const char *, kortex_driver::TEST_COMMAND_COUNT> TEST_COMMAND_NAMES = {
  "inject_arm_state",    "inject_actuator_fault", "inject_base_fault",    "inject_udp_exception",
  "inject_udp_delay_us", "inject_tcp_exception",  "inject_prepare_error", "reset_stats"};
constexpr std::array<const char *, kortex_driver::TEST_STATE_COUNT> TEST_STATE_NAMES = {
  "cycle_count",      "write_branch",      "arm_state",    "servoing_mode",
  "feedback_age",     "caught_exceptions", "inject_cycle", "react_cycle",
  "max_feedback_age", "late_reply_cycles", "late_replies", "max_reply_delay_cycles",
  "lost_replies",     "max_read_us",       "max_write_us", "max_period_us",
  "overrun_cycles",   "fault_cycles"};

double elapsedUs(
  std::chrono::steady_clock::time_point start, std::chrono::steady_clock::time_point end)
{
  return std::chrono::duration<double, std::micro>(end - start).count();
}

bool isSameValue(double a, double b) { return (std::isnan(a) && std::isnan(b)) || a == b; }

// Major and minor number of a version such as "2.5.2-r.2". Returns false if it cannot be read.
bool parse_major_minor(const std::string & version, int & major, int & minor)
{
  return std::sscanf(version.c_str(), "%d.%d", &major, &minor) == 2;
}

// A robot fault: arm in fault, or a fault bit of the base or of an actuator. SERVOING_READY is
// not a fault.
bool hasRobotFault(const k_api::BaseCyclic::Feedback & feedback)
{
  if (
    feedback.base().active_state() == k_api::Common::ARMSTATE_IN_FAULT ||
    feedback.base().fault_bank_a() != 0 || feedback.base().fault_bank_b() != 0)
  {
    return true;
  }
  for (int i = 0; i < feedback.actuators_size(); ++i)
  {
    if (feedback.actuators(i).fault_bank_a() != 0 || feedback.actuators(i).fault_bank_b() != 0)
    {
      return true;
    }
  }
  return false;
}
}  // namespace

namespace kortex_driver
{
KortexMultiInterfaceHardware::KortexConnection::KortexConnection()
: router_tcp{
    &transport_tcp,
    [](k_api::KError err) { cout << "_________ callback error _________" << err.toString(); }},
  session_manager{&router_tcp},
  transport_udp{false},  // No receive thread: read() reads the socket
  router_udp{
    &transport_udp,
    [](k_api::KError err) { cout << "_________ callback error _________" << err.toString(); }},
  session_manager_udp{&router_udp},
  base{&router_tcp},
  base_cyclic{&router_udp}
{
}

KortexMultiInterfaceHardware::KortexMultiInterfaceHardware()
: k_api_twist_(nullptr),
  gripper_motor_command_(nullptr),
  gripper_command_max_velocity_(100.0),
  gripper_command_max_force_(100.0),
  servoing_mode_hw_(k_api::Base::ServoingModeInformation()),
  joint_based_controller_running_(false),
  twist_controller_running_(false),
  gripper_controller_running_(false),
  fault_controller_running_(false),
  stop_joint_based_controller_(false),
  stop_twist_controller_(false),
  stop_gripper_controller_(false),
  stop_fault_controller_(false),
  start_joint_based_controller_(false),
  start_twist_controller_(false),
  start_gripper_controller_(false),
  start_fault_controller_(false),
  gripper_joint_name_(""),
  use_internal_bus_gripper_comm_(false)
{
}

KortexMultiInterfaceHardware::~KortexMultiInterfaceHardware()
{
  // The worker finishes its open requests, then stops
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stop_ = true;
  }
  worker_cv_.notify_all();
  if (worker_.joinable())
  {
    worker_.join();
  }
}

CallbackReturn KortexMultiInterfaceHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  RCLCPP_INFO(get_logger(), "Configuring Hardware Interface");
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  const auto & info = get_hardware_info();
  // read(), write() and the reply callbacks must run in the controller manager thread
  if (info.is_async)
  {
    RCLCPP_ERROR(get_logger(), "The Kortex driver must run synchronously: set is_async to false.");
    return CallbackReturn::ERROR;
  }

  // Returns an empty string for a missing parameter
  const auto get_parameter = [&info](const std::string & name) -> std::string
  {
    const auto it = info.hardware_parameters.find(name);
    return it == info.hardware_parameters.end() ? std::string() : it->second;
  };

  // The robot's IP address.
  std::string robot_ip = get_parameter("robot_ip");
  if (robot_ip.empty())
  {
    RCLCPP_ERROR(get_logger(), "Robot ip is empty!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Robot ip is '%s'", robot_ip.c_str());
  }
  // Username to log into the robot controller
  std::string username = get_parameter("username");
  if (username.empty())
  {
    RCLCPP_ERROR(get_logger(), "Username is empty!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Username is '%s'", username.c_str());
  }
  // Password to log into the robot controller
  std::string password = get_parameter("password");
  if (password.empty())
  {
    RCLCPP_ERROR(get_logger(), "Password is empty!");
    return CallbackReturn::ERROR;
  }
  int port = std::stoi(get_parameter("port"));
  if (port <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Incorrect port number!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Port used '%d'", port);
  }
  int port_realtime = std::stoi(get_parameter("port_realtime"));
  if (port_realtime <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Incorrect realtime port number!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Realtime port used '%d'", port_realtime);
  }

  int session_inactivity_timeout = std::stoi(get_parameter("session_inactivity_timeout_ms"));
  if (session_inactivity_timeout <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Incorrect session inactivity timeout!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Session inactivity timeout is '%d'", session_inactivity_timeout);
  }
  int connection_inactivity_timeout = std::stoi(get_parameter("connection_inactivity_timeout_ms"));
  if (connection_inactivity_timeout <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Incorrect connection inactivity timeout!");
    return CallbackReturn::ERROR;
  }
  else
  {
    RCLCPP_INFO(
      get_logger(), "Connection inactivity timeout is '%d'", connection_inactivity_timeout);
  }
  // gripper joint name
  gripper_joint_name_ = get_parameter("gripper_joint_name");
  if (gripper_joint_name_.empty())
  {
    RCLCPP_ERROR(get_logger(), "Gripper joint name is empty!");
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Gripper joint name is '%s'", gripper_joint_name_.c_str());
  }

  gripper_command_max_velocity_ = std::stod(get_parameter("gripper_max_velocity"));
  gripper_command_max_force_ = std::stod(get_parameter("gripper_max_force"));

  // Optional, number of cycles without a reply before read() returns ERROR
  const std::string max_feedback_age_cycles = get_parameter("max_feedback_age_cycles");
  if (!max_feedback_age_cycles.empty())
  {
    const int value = std::stoi(max_feedback_age_cycles);
    if (value <= 0)
    {
      RCLCPP_ERROR(get_logger(), "Incorrect max_feedback_age_cycles '%d'!", value);
      return CallbackReturn::ERROR;
    }
    max_feedback_age_cycles_ = static_cast<std::uint64_t>(value);
  }
  RCLCPP_INFO(get_logger(), "Max feedback age is '%lu' cycles", max_feedback_age_cycles_);

  // Optional SCHED_FIFO priority and CPU cores of the threads that the Kortex API starts
  const std::string kortex_threads_priority = get_parameter("kortex_threads_priority");
  if (!kortex_threads_priority.empty())
  {
    kortex_threads_priority_ = std::stoi(kortex_threads_priority);
    if (kortex_threads_priority_ < 0 || kortex_threads_priority_ > 99)
    {
      RCLCPP_ERROR(
        get_logger(), "Incorrect kortex_threads_priority '%d'! Use 0 to 99.",
        kortex_threads_priority_);
      return CallbackReturn::ERROR;
    }
  }
  const std::string kortex_threads_cpus = get_parameter("kortex_threads_cpus");
  if (!kortex_threads_cpus.empty())
  {
    kortex_threads_cpus_ = realtime_tools::parse_cpu_list(kortex_threads_cpus);
    if (kortex_threads_cpus_.empty())
    {
      RCLCPP_ERROR(
        get_logger(), "Incorrect kortex_threads_cpus '%s'!", kortex_threads_cpus.c_str());
      return CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(
    get_logger(), "Kortex threads: priority '%d', CPU cores '%s'", kortex_threads_priority_,
    kortex_threads_cpus.empty() ? "no change" : kortex_threads_cpus.c_str());

  // Connection data, used in on_configure
  robot_ip_ = robot_ip;
  port_ = port;
  port_realtime_ = port_realtime;
  create_session_info_.set_username(username);
  create_session_info_.set_password(password);
  create_session_info_.set_session_inactivity_timeout(
    session_inactivity_timeout);  // (milliseconds)
  create_session_info_.set_connection_inactivity_timeout(
    connection_inactivity_timeout);  // (milliseconds)

  // initialize kortex api twist commandd
  {
    k_api_twist_command_.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_TOOL);
    k_api_twist_ = k_api_twist_command_.mutable_twist();
  }

  // The robot is not connected yet, so the arm size comes from the URDF.
  // on_configure checks it against the actuator count of the robot.
  actuator_count_ = static_cast<std::size_t>(std::count_if(
    get_hardware_info().joints.begin(), get_hardware_info().joints.end(),
    [this](const hardware_interface::ComponentInfo & joint)
    { return joint.name != gripper_joint_name_; }));

  arm_positions_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_velocities_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_efforts_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_commands_positions_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_commands_velocities_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_commands_efforts_.resize(actuator_count_, std::numeric_limits<double>::quiet_NaN());
  arm_joints_control_level_.resize(
    actuator_count_, integration_lvl_t::UNDEFINED);  // start in undefined
  gripper_command_position_ = std::numeric_limits<double>::quiet_NaN();
  gripper_position_ = std::numeric_limits<double>::quiet_NaN();

  // set size of the twist interface
  twist_commands_.resize(6, 0.0);

  // The member vectors keep their size from here on, so the pointers stay valid
  std::size_t arm_index = 0;
  for (const auto & joint : get_hardware_info().joints)
  {
    if (joint.name == gripper_joint_name_)
    {
      state_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_POSITION, &gripper_position_);
      state_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_VELOCITY, &gripper_velocity_);
    }
    else
    {
      state_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_POSITION, &arm_positions_[arm_index]);
      state_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_VELOCITY, &arm_velocities_[arm_index]);
      state_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_EFFORT, &arm_efforts_[arm_index]);
      ++arm_index;
    }
  }
  // state interface which reports if robot is faulted
  state_values_.emplace_back("reset_fault/internal_fault", &in_fault_);

  arm_index = 0;
  for (const auto & joint : get_hardware_info().joints)
  {
    if (joint.name == gripper_joint_name_)
    {
      command_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_POSITION, &gripper_command_position_);
      command_values_.emplace_back(
        joint.name + "/set_gripper_max_velocity", &gripper_speed_command_);
      command_values_.emplace_back(joint.name + "/set_gripper_max_effort", &gripper_force_command_);
    }
    else
    {
      command_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_POSITION, &arm_commands_positions_[arm_index]);
      command_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_VELOCITY,
        &arm_commands_velocities_[arm_index]);
      command_values_.emplace_back(
        joint.name + "/" + hardware_interface::HW_IF_EFFORT, &arm_commands_efforts_[arm_index]);
      ++arm_index;
    }
  }
  gripper_speed_command_ = gripper_command_max_velocity_;
  gripper_force_command_ = gripper_command_max_force_;

  // twist command interfaces
  const std::vector<std::string> twist_names = {"twist.linear.x",  "twist.linear.y",
                                                "twist.linear.z",  "twist.angular.x",
                                                "twist.angular.y", "twist.angular.z"};
  for (std::size_t i = 0; i < twist_names.size(); ++i)
  {
    command_values_.emplace_back("tcp/" + twist_names[i], &twist_commands_[i]);
  }

  command_values_.emplace_back("reset_fault/command", &reset_fault_cmd_);
  command_values_.emplace_back("reset_fault/async_success", &reset_fault_async_success_);

  // Test interfaces for fault injection and diagnostics
  const std::string use_test_interfaces = get_parameter("use_test_interfaces");
  use_test_interfaces_ = (use_test_interfaces == "true") || (use_test_interfaces == "True");
  test_commands_.fill(std::numeric_limits<double>::quiet_NaN());
  test_commands_last_.fill(std::numeric_limits<double>::quiet_NaN());
  test_states_.fill(0.0);
  test_states_[INJECT_CYCLE] = std::numeric_limits<double>::quiet_NaN();
  test_states_[REACT_CYCLE] = std::numeric_limits<double>::quiet_NaN();
  if (get_hardware_info().rw_rate > 0)
  {
    overrun_period_us_ = 1.5e6 / get_hardware_info().rw_rate;
  }

  // Optional cycle statistics in the log: window length (0: off) and limit of read() to the end
  // of write() (0: one hardware period)
  const std::string statistics_log_period = get_parameter("statistics_log_period_s");
  const std::string statistics_cycle_limit = get_parameter("statistics_cycle_limit_us");
  const double log_period_s =
    statistics_log_period.empty() ? 0.0 : std::stod(statistics_log_period);
  double cycle_limit_us = statistics_cycle_limit.empty() ? 0.0 : std::stod(statistics_cycle_limit);
  if (log_period_s < 0.0 || cycle_limit_us < 0.0)
  {
    RCLCPP_ERROR(
      get_logger(), "Incorrect statistics_log_period_s '%f' or statistics_cycle_limit_us '%f'!",
      log_period_s, cycle_limit_us);
    return CallbackReturn::ERROR;
  }
  if (cycle_limit_us == 0.0)
  {
    cycle_limit_us = overrun_period_us_ / 1.5;
  }
  cycle_stats_.configure(log_period_s, cycle_limit_us, overrun_period_us_);
  if (cycle_stats_.enabled())
  {
    RCLCPP_INFO(
      get_logger(), "Cycle statistics in the log every %.1f s, cycle limit %.0f us", log_period_s,
      cycle_limit_us);
  }
  if (use_test_interfaces_)
  {
    RCLCPP_WARN(
      get_logger(), "Test interfaces for fault injection are enabled. Do not use in production!");
    for (std::size_t i = 0; i < TEST_STATE_COUNT; ++i)
    {
      state_values_.emplace_back(
        std::string(TEST_PREFIX) + "/" + TEST_STATE_NAMES[i], &test_states_[i]);
    }
    for (std::size_t i = 0; i < TEST_COMMAND_COUNT; ++i)
    {
      command_values_.emplace_back(
        std::string(TEST_PREFIX) + "/" + TEST_COMMAND_NAMES[i], &test_commands_[i]);
    }
  }

  for (const hardware_interface::ComponentInfo & joint : get_hardware_info().joints)
  {
    if (!(joint.command_interfaces[0].name == hardware_interface::HW_IF_POSITION ||
          joint.command_interfaces[0].name == hardware_interface::HW_IF_VELOCITY ||
          joint.command_interfaces[0].name == hardware_interface::HW_IF_EFFORT))
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has %s command interface. Expected %s, %s, or %s.",
        joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_EFFORT);
      return CallbackReturn::ERROR;
    }

    if (!(joint.state_interfaces[0].name == hardware_interface::HW_IF_POSITION ||
          joint.state_interfaces[0].name == hardware_interface::HW_IF_VELOCITY ||
          joint.state_interfaces[0].name == hardware_interface::HW_IF_EFFORT))
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has %s state interface. Expected %s, %s, or %s.",
        joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_EFFORT);
      return CallbackReturn::ERROR;
    }
  }

  if (
    (get_parameter("use_internal_bus_gripper_comm") == "true") ||
    (get_parameter("use_internal_bus_gripper_comm") == "True"))
  {
    use_internal_bus_gripper_comm_ = true;
    RCLCPP_INFO(get_logger(), "Using internal bus communication for gripper!");
  }

  // Worker for the TCP calls of the transitions that can run in the real-time loop
  worker_ = std::thread(&KortexMultiInterfaceHardware::runWorker, this);

  RCLCPP_INFO(get_logger(), "Hardware Interface successfully configured");
  return CallbackReturn::SUCCESS;
}

CallbackReturn KortexMultiInterfaceHardware::on_configure(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  // An on_error() before can still close the old connection in the worker
  if (!waitForWorker())
  {
    return CallbackReturn::ERROR;
  }

  state_handles_.clear();
  for (const auto & [name, value] : state_values_)
  {
    state_handles_.push_back(get_state_interface_handle(name));
  }
  command_handles_.clear();
  for (const auto & [name, value] : command_values_)
  {
    command_handles_.push_back(get_command_interface_handle(name));
  }
  reset_fault_cmd_handle_ = get_command_interface_handle("reset_fault/command");
  reset_fault_async_success_handle_ = get_command_interface_handle("reset_fault/async_success");
  writeCommandInterfaces();

  RCLCPP_INFO_STREAM(get_logger(), "Connecting to robot at " << robot_ip_);

  // The connection steps throw on failure. Close what is open, so the next configure starts clean.
  try
  {
    return connect();
  }
  catch (const std::exception & ex)
  {
    RCLCPP_ERROR(get_logger(), "Could not connect to the robot: %s", ex.what());
    disconnect();
    return CallbackReturn::ERROR;
  }
}

CallbackReturn KortexMultiInterfaceHardware::connect()
{
  kortex_ = std::make_unique<KortexConnection>();
  {
    // connect() and CreateSession() start the Kortex threads, which copy these settings. The guard
    // restores this thread, which belongs to the controller manager, at the end of the block.
    const ScopedThreadSettings kortex_thread_settings(
      get_logger(), kortex_threads_priority_, kortex_threads_cpus_, "kortex_io");

    kortex_->transport_tcp.connect(robot_ip_, port_);
    kortex_->transport_udp.connect(robot_ip_, port_realtime_);

    // Session manager service wrapper
    RCLCPP_INFO(get_logger(), "Creating session for communication");
    kortex_->session_manager.CreateSession(create_session_info_);
    connected_ = true;
    callWithUdpReceive([this]()
                       { kortex_->session_manager_udp.CreateSession(create_session_info_); });
  }
  RCLCPP_INFO(get_logger(), "Session created");

  // reset faults, stay in single level servoing until on_activate
  {
    servoing_mode_hw_.set_servoing_mode(Kinova::Api::Base::SINGLE_LEVEL_SERVOING);
    kortex_->base.SetServoingMode(servoing_mode_hw_);
    arm_mode_ = Kinova::Api::Base::SINGLE_LEVEL_SERVOING;

    try
    {
      kortex_->base.ClearFaults();
    }
    catch (k_api::KDetailedException & ex)
    {
      RCLCPP_ERROR_STREAM(get_logger(), "Kortex exception: " << ex.what());

      RCLCPP_ERROR_STREAM(
        get_logger(), "Error sub-code: " << k_api::SubErrorCodes_Name(
                        k_api::SubErrorCodes((ex.getErrorInfo().getError().error_sub_code()))));
    }
  }

  checkFirmwareVersion();

  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  const auto robot_actuator_count =
    static_cast<std::size_t>(kortex_->base.GetActuatorCount().count());
  RCLCPP_INFO(get_logger(), "Actuator count reported by robot is '%lu'", robot_actuator_count);
  if (robot_actuator_count != actuator_count_)
  {
    RCLCPP_FATAL(
      get_logger(), "The URDF has %lu arm joints, but the robot reports %lu actuators.",
      actuator_count_, robot_actuator_count);
    disconnect();
    return CallbackReturn::ERROR;
  }

  // read() was not called while unconfigured: do not count that time as a period
  last_read_start_ = {};
  cycle_stats_.restart();
  // First feedback, read() also uses it in the inactive state
  callWithUdpReceive([this]() { feedback_ = kortex_->base_cyclic.RefreshFeedback(); });
  // No gripper velocity from a position of an earlier connection
  gripper_position_ = std::numeric_limits<double>::quiet_NaN();
  // Frames of an earlier connection get no reply. Start with age 0.
  newest_seq_ = sent_seq_;

  return CallbackReturn::SUCCESS;
}

CallbackReturn KortexMultiInterfaceHardware::on_cleanup(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  if (!waitForWorker())
  {
    return CallbackReturn::ERROR;
  }
  disconnect();
  return CallbackReturn::SUCCESS;
}

CallbackReturn KortexMultiInterfaceHardware::on_shutdown(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  if (!waitForWorker())
  {
    return CallbackReturn::ERROR;
  }
  if (connected_)
  {
    setSingleLevelServoing();
    arm_mode_ = k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
  }
  disconnect();
  return CallbackReturn::SUCCESS;
}

CallbackReturn KortexMultiInterfaceHardware::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_ERROR(
    get_logger(), "Error in state '%s'. Closing the connection to the robot.",
    previous_state.label().c_str());

  // on_error() can run in the real-time loop. The worker makes the TCP calls.
  std::uint32_t requests = DISCONNECT;
  if (connected_ && arm_mode_ == k_api::Base::ServoingMode::LOW_LEVEL_SERVOING)
  {
    requests |= LEAVE_LOW_LEVEL;
  }
  arm_mode_ = k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
  requestWorker(requests);

  // The controllers are stopped without a mode switch, so start again from no controller
  joint_based_controller_running_ = twist_controller_running_ = gripper_controller_running_ =
    fault_controller_running_ = false;
  stop_joint_based_controller_ = stop_twist_controller_ = stop_gripper_controller_ =
    stop_fault_controller_ = false;
  start_joint_based_controller_ = start_twist_controller_ = start_gripper_controller_ =
    start_fault_controller_ = false;
  start_modes_.clear();
  stop_modes_.clear();
  switch_requests_ = 0;
  active_ = false;
  fault_reset_running_ = false;
  clearTestInjections();

  // The hardware goes to unconfigured. on_configure waits for the worker and connects again.
  return CallbackReturn::SUCCESS;
}

void KortexMultiInterfaceHardware::checkFirmwareVersion()
{
  // Set by CMakeLists.txt
  const int api_major = KORTEX_API_VERSION_MAJOR;
  const int api_minor = KORTEX_API_VERSION_MINOR;
  try
  {
    const auto versions = kortex_->base.GetFirmwareBundleVersions();
    const auto & firmware = versions.main_bundle_version();
    RCLCPP_INFO(
      get_logger(), "Kortex API version is '%s', robot firmware version is '%s'.",
      KORTEX_API_VERSION, firmware.c_str());
    for (const auto & component : versions.components_versions())
    {
      RCLCPP_DEBUG(
        get_logger(), "Firmware of '%s' (device %u) is '%s'.", component.name().c_str(),
        component.device_id(), component.version().c_str());
    }

    int major = 0;
    int minor = 0;
    if (!parse_major_minor(firmware, major, minor))
    {
      RCLCPP_WARN(
        get_logger(), "Could not read the robot firmware version '%s'.", firmware.c_str());
    }
    else if (major < api_major || (major == api_major && minor < api_minor))
    {
      RCLCPP_WARN(
        get_logger(),
        "Robot firmware '%s' is older than the Kortex API '%s' of this driver. Update the robot "
        "to firmware %d.%d.x (Kinova Web App, Upgrade page).",
        firmware.c_str(), KORTEX_API_VERSION, api_major, api_minor);
    }
  }
  catch (const std::exception & ex)
  {
    RCLCPP_WARN(get_logger(), "Could not read the robot firmware version: %s", ex.what());
  }
}

void KortexMultiInterfaceHardware::setSingleLevelServoing()
{
  auto servoing_mode = k_api::Base::ServoingModeInformation();
  servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
  injectTcpFault();
  kortex_->base.SetServoingMode(servoing_mode, 0, {false, 0, 1000});
}

void KortexMultiInterfaceHardware::requestWorker(std::uint32_t requests)
{
  // No lock and no allocation: safe in the real-time loop. A missed wake-up costs at most one
  // poll period of the worker.
  worker_requests_.fetch_or(requests);
  worker_cv_.notify_one();
}

bool KortexMultiInterfaceHardware::waitForWorker()
{
  std::unique_lock<std::mutex> lock(worker_mutex_);
  const bool idle = worker_cv_.wait_for(
    lock, WORKER_WAIT_TIMEOUT, [this]() { return worker_requests_ == 0 && !worker_busy_; });
  if (!idle)
  {
    RCLCPP_ERROR(get_logger(), "The worker thread did not finish its robot calls in time.");
  }
  return idle;
}

void KortexMultiInterfaceHardware::runWorker()
{
  while (true)
  {
    std::uint32_t requests = 0;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      worker_cv_.wait_for(
        lock, WORKER_POLL_PERIOD, [this]() { return worker_requests_ != 0 || worker_stop_; });
      // Take the requests and mark busy in one step, so waitForWorker() never sees idle while a
      // request runs
      requests = worker_requests_.exchange(0);
      if (requests == 0 && worker_stop_)
      {
        return;
      }
      worker_busy_ = requests != 0;
    }
    if (const auto statistics = cycle_stats_.takeWindow())
    {
      RCLCPP_INFO(get_logger(), "%s", statistics->c_str());
    }
    if (requests == 0)
    {
      continue;
    }

    if (requests & FAULT_RESET)
    {
      resetFault(fault_reset_mode_);
    }
    if (requests & SEND_GRIPPER)
    {
      sendGripperTarget();
    }
    if (requests & LEAVE_LOW_LEVEL)
    {
      try
      {
        setSingleLevelServoing();
      }
      catch (const std::exception & ex)
      {
        ++caught_exceptions_;
        RCLCPP_ERROR(get_logger(), "Could not set single level servoing: %s", ex.what());
      }
    }
    if (requests & DISCONNECT)
    {
      disconnect();
      gripper_target_sent_ = NO_CMD;
    }

    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      worker_busy_ = false;
    }
    worker_cv_.notify_all();
  }
}

void KortexMultiInterfaceHardware::resetFault(k_api::Base::ServoingMode servoing_mode)
{
  // The fault controller waits for a result, so always store one
  double result = 0.0;
  try
  {
    auto mode = k_api::Base::ServoingModeInformation();
    mode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    injectTcpFault();
    kortex_->base.SetServoingMode(mode);
    // apply emergency stop - twice to make it sure as calling it once appeared to be unreliable
    // (detected by testing)
    kortex_->base.ApplyEmergencyStop(0, {false, 0, 100});
    kortex_->base.ApplyEmergencyStop(0, {false, 0, 100});
    kortex_->base.ClearFaults();
    // back to original servoing mode
    if (
      servoing_mode == k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING ||
      servoing_mode == k_api::Base::ServoingMode::LOW_LEVEL_SERVOING)
    {
      mode.set_servoing_mode(servoing_mode);
      kortex_->base.SetServoingMode(mode);
    }
    result = 1.0;
  }
  catch (k_api::KDetailedException & ex)
  {
    RCLCPP_ERROR(
      get_logger(), "Fault reset failed: %s, sub-code %s", ex.what(),
      k_api::SubErrorCodes_Name(k_api::SubErrorCodes(ex.getErrorInfo().getError().error_sub_code()))
        .c_str());
  }
  catch (const std::exception & ex)
  {
    RCLCPP_ERROR(get_logger(), "Fault reset failed: %s", ex.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(get_logger(), "Fault reset failed.");
  }
  if (result == 0.0)
  {
    ++caught_exceptions_;
  }
  fault_reset_result_ = result;
}

void KortexMultiInterfaceHardware::sendGripperTarget()
{
  // A position command is an absolute target: send each new target once
  const double target = gripper_target_;
  if (std::isnan(target) || target == gripper_target_sent_)
  {
    return;
  }
  k_api::Base::GripperCommand gripper_command;
  gripper_command.set_mode(k_api::Base::GRIPPER_POSITION);
  auto finger = gripper_command.mutable_gripper()->add_finger();
  finger->set_finger_identifier(1);
  finger->set_value(static_cast<float>(target));
  try
  {
    injectTcpFault();
    kortex_->base.SendGripperCommand(gripper_command);
    gripper_target_sent_ = target;
  }
  catch (const std::exception & ex)
  {
    ++caught_exceptions_;
    RCLCPP_ERROR(get_logger(), "Could not send the gripper command: %s", ex.what());
  }
}

void KortexMultiInterfaceHardware::disconnect()
{
  if (!kortex_)
  {
    return;
  }
  if (connected_)
  {
    // Close API session. Continue on failure, the connection can be broken.
    const std::function<void()> close_sessions[] = {
      [this]() { kortex_->session_manager.CloseSession(); },
      [this]() { callWithUdpReceive([this]() { kortex_->session_manager_udp.CloseSession(); }); }};
    for (const auto & close_session : close_sessions)
    {
      try
      {
        close_session();
      }
      catch (const std::exception & ex)
      {
        RCLCPP_ERROR(get_logger(), "Could not close the session: %s", ex.what());
      }
    }
  }

  // Do not call RouterClient::SetActivationStatus(false): it clears the message callback of the
  // transport, and a frame that arrives before the receive thread stops then crashes the process.
  kortex_->transport_tcp.disconnect();
  kortex_->transport_udp.disconnect();
  kortex_.reset();
  connected_ = false;
}

void KortexMultiInterfaceHardware::callWithUdpReceive(const std::function<void()> & call)
{
  // The UDP transport has no receive thread, so a second thread reads the socket until the
  // call returns
  std::atomic<bool> done{false};
  std::thread receiver(
    [this, &done]()
    {
      while (!done)
      {
        kortex_->transport_udp.processReceive(1000L);  // 1 ms
      }
    });
  try
  {
    call();
  }
  catch (...)
  {
    done = true;
    receiver.join();
    throw;
  }
  done = true;
  receiver.join();
}

std::vector<hardware_interface::InterfaceDescription>
KortexMultiInterfaceHardware::export_unlisted_state_interface_descriptions()
{
  return unlisted_descriptions(state_values_, joint_state_interfaces_);
}

std::vector<hardware_interface::InterfaceDescription>
KortexMultiInterfaceHardware::export_unlisted_command_interface_descriptions()
{
  return unlisted_descriptions(command_values_, joint_command_interfaces_);
}

return_type KortexMultiInterfaceHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  hardware_interface::return_type ret_val = hardware_interface::return_type::OK;

  // reset auxiliary switching booleans
  stop_joint_based_controller_ = stop_twist_controller_ = stop_fault_controller_ =
    stop_gripper_controller_ = false;
  start_joint_based_controller_ = start_twist_controller_ = start_fault_controller_ =
    start_gripper_controller_ = false;

  start_modes_.clear();
  stop_modes_.clear();

  // Stopping interfaces
  // add stop interface per joint in tmp var for later check
  for (const auto & key : stop_interfaces)
  {
    for (auto & joint : get_hardware_info().joints)
    {
      if (
        key == joint.name + "/" + hardware_interface::HW_IF_POSITION &&
        joint.name == gripper_joint_name_)
      {
        stop_modes_.emplace_back(StopStartInterface::STOP_GRIPPER);
        continue;
      }
      if (
        key == joint.name + "/" + hardware_interface::HW_IF_VELOCITY &&
        joint.name == gripper_joint_name_)
      {
        continue;
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_POSITION)
      {
        stop_modes_.emplace_back(StopStartInterface::STOP_POS_VEL);
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_VELOCITY)
      {
        stop_modes_.emplace_back(StopStartInterface::STOP_POS_VEL);
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_EFFORT)
      {
        continue;
        // not supporting effort command interface
        //              start_modes_.emplace_back(hardware_interface::HW_IF_EFFORT);
        RCLCPP_ERROR(
          get_logger(),
          "KortexMultiInterfaceHardware does not support effort command "
          "interface!");
      }
    }
    if (
      (key == "tcp/twist.linear.x") || (key == "tcp/twist.linear.y") ||
      (key == "tcp/twist.linear.z") || (key == "tcp/twist.angular.x") ||
      (key == "tcp/twist.angular.y") || (key == "tcp/twist.angular.z"))
    {
      stop_modes_.emplace_back(StopStartInterface::STOP_TWIST);
    }
    if ((key == "reset_fault/command") || (key == "reset_fault/async_success"))
    {
      stop_modes_.emplace_back(StopStartInterface::STOP_FAULT_CTRL);
    }
  }

  // Starting interfaces
  // add start interface per joint in tmp var for later check
  for (const auto & key : start_interfaces)
  {
    for (auto & joint : get_hardware_info().joints)
    {
      if (
        key == joint.name + "/" + hardware_interface::HW_IF_POSITION &&
        joint.name == gripper_joint_name_)
      {
        start_modes_.emplace_back(StopStartInterface::START_GRIPPER);
        continue;
      }
      if (
        key == joint.name + "/" + hardware_interface::HW_IF_VELOCITY &&
        joint.name == gripper_joint_name_)
      {
        continue;
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_POSITION)
      {
        start_modes_.emplace_back(StopStartInterface::START_POS_VEL);
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_VELOCITY)
      {
        start_modes_.emplace_back(StopStartInterface::START_POS_VEL);
      }
      if (key == joint.name + "/" + hardware_interface::HW_IF_EFFORT)
      {
        continue;
        RCLCPP_ERROR(
          get_logger(),
          "KortexMultiInterfaceHardware does not support effort command "
          "interface!");
      }
    }
    if (
      (key == "tcp/twist.linear.x") || (key == "tcp/twist.linear.y") ||
      (key == "tcp/twist.linear.z") || (key == "tcp/twist.angular.x") ||
      (key == "tcp/twist.angular.y") || (key == "tcp/twist.angular.z"))
    {
      start_modes_.emplace_back(StopStartInterface::START_TWIST);
    }
    if ((key == "reset_fault/command") || (key == "reset_fault/async_success"))
    {
      start_modes_.emplace_back(StopStartInterface::START_FAULT_CTRL);
    }
  }

  // prepare flags for performing the switch
  if (
    !stop_modes_.empty() &&
    std::find(stop_modes_.begin(), stop_modes_.end(), StopStartInterface::STOP_POS_VEL) !=
      stop_modes_.end())
  {
    stop_joint_based_controller_ = true;
  }
  if (
    !stop_modes_.empty() &&
    std::find(stop_modes_.begin(), stop_modes_.end(), StopStartInterface::STOP_TWIST) !=
      stop_modes_.end())
  {
    stop_twist_controller_ = true;
  }
  if (
    !stop_modes_.empty() &&
    std::find(stop_modes_.begin(), stop_modes_.end(), StopStartInterface::STOP_GRIPPER) !=
      stop_modes_.end())
  {
    stop_gripper_controller_ = true;
  }
  if (
    !stop_modes_.empty() &&
    std::find(stop_modes_.begin(), stop_modes_.end(), StopStartInterface::STOP_FAULT_CTRL) !=
      stop_modes_.end())
  {
    stop_fault_controller_ = true;
  }

  if (
    !start_modes_.empty() &&
    (std::find(start_modes_.begin(), start_modes_.end(), StopStartInterface::START_POS_VEL) !=
     start_modes_.end()))
  {
    start_joint_based_controller_ = true;
  }
  if (
    !start_modes_.empty() &&
    std::find(start_modes_.begin(), start_modes_.end(), StopStartInterface::START_TWIST) !=
      start_modes_.end())
  {
    start_twist_controller_ = true;
  }
  if (
    !start_modes_.empty() &&
    (std::find(start_modes_.begin(), start_modes_.end(), StopStartInterface::START_GRIPPER) !=
     start_modes_.end()))
  {
    start_gripper_controller_ = true;
  }
  if (
    !start_modes_.empty() &&
    (std::find(start_modes_.begin(), start_modes_.end(), StopStartInterface::START_FAULT_CTRL) !=
     start_modes_.end()))
  {
    start_fault_controller_ = true;
  }

  if (use_test_interfaces_ && test_commands_[INJECT_PREPARE_ERROR] > 0.0)
  {
    RCLCPP_WARN(get_logger(), "Injected error in prepare_command_mode_switch.");
    return hardware_interface::return_type::ERROR;
  }

  // handle exclusiveness between twist and joint based controller
  if (twist_controller_running_ && start_joint_based_controller_ && !stop_twist_controller_)
  {
    RCLCPP_ERROR(
      get_logger(), "Can't start joint based controller while twist controller is running!");
    return hardware_interface::return_type::ERROR;
  }
  if (joint_based_controller_running_ && start_twist_controller_ && !stop_joint_based_controller_)
  {
    RCLCPP_ERROR(
      get_logger(), "Can't start twist controller while joint based controller is running!");
    return hardware_interface::return_type::ERROR;
  }

  // Set the servoing mode here, not in perform_command_mode_switch(), which can run in the RT loop
  k_api::Base::ServoingMode new_mode = arm_mode_;
  if (start_joint_based_controller_)
  {
    new_mode = k_api::Base::ServoingMode::LOW_LEVEL_SERVOING;
  }
  if (start_twist_controller_)
  {
    new_mode = k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
  }
  if (new_mode != arm_mode_)
  {
    // A fault reset or LEAVE_LOW_LEVEL in the worker also sets the servoing mode
    if (!waitForWorker())
    {
      return hardware_interface::return_type::ERROR;
    }
    try
    {
      auto mode = k_api::Base::ServoingModeInformation();
      mode.set_servoing_mode(new_mode);
      injectTcpFault();
      kortex_->base.SetServoingMode(mode);
    }
    catch (const std::exception & ex)
    {
      RCLCPP_ERROR(get_logger(), "Could not set the servoing mode: %s", ex.what());
      return hardware_interface::return_type::ERROR;
    }
  }

  return ret_val;
}

return_type KortexMultiInterfaceHardware::perform_command_mode_switch(
  const vector<std::string> & /*start_interfaces*/, const vector<std::string> & /*stop_interfaces*/)
{
  // No robot call and no shared data here: read() applies the switch in the RT loop
  std::uint32_t requests = 0;
  requests |= stop_joint_based_controller_ ? STOP_JOINT : 0u;
  requests |= stop_twist_controller_ ? STOP_TWIST : 0u;
  requests |= stop_gripper_controller_ ? STOP_GRIPPER : 0u;
  requests |= stop_fault_controller_ ? STOP_FAULT : 0u;
  requests |= start_joint_based_controller_ ? START_JOINT : 0u;
  requests |= start_twist_controller_ ? START_TWIST : 0u;
  requests |= start_gripper_controller_ ? START_GRIPPER : 0u;
  requests |= start_fault_controller_ ? START_FAULT : 0u;
  switch_requests_.fetch_or(requests);

  // reset auxiliary switching booleans
  stop_joint_based_controller_ = stop_twist_controller_ = stop_fault_controller_ =
    stop_gripper_controller_ = false;
  start_joint_based_controller_ = start_twist_controller_ = start_fault_controller_ =
    start_gripper_controller_ = false;

  start_modes_.clear();
  stop_modes_.clear();

  return return_type::OK;
}

void KortexMultiInterfaceHardware::applySwitch(std::uint32_t requests)
{
  // Stop first, then start. prepare_command_mode_switch() has set the servoing mode.
  if (requests & STOP_JOINT)
  {
    joint_based_controller_running_ = false;
    arm_commands_positions_ = arm_positions_;
    std::fill(arm_commands_velocities_.begin(), arm_commands_velocities_.end(), 0.0);
  }
  if (requests & STOP_TWIST)
  {
    twist_controller_running_ = false;
    twist_commands_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  }
  if (requests & STOP_GRIPPER)
  {
    gripper_controller_running_ = false;
    gripper_command_position_ = gripper_position_;
    // The next gripper controller can claim only the position: start it with the default speed
    // and force
    gripper_speed_command_ = gripper_command_max_velocity_;
    gripper_force_command_ = gripper_command_max_force_;
  }
  if (requests & STOP_FAULT)
  {
    fault_controller_running_ = false;
  }

  if (requests & START_JOINT)
  {
    arm_mode_ = k_api::Base::ServoingMode::LOW_LEVEL_SERVOING;
    twist_controller_running_ = false;
    arm_commands_positions_ = arm_positions_;
    std::fill(arm_commands_velocities_.begin(), arm_commands_velocities_.end(), 0.0);
    joint_based_controller_running_ = true;
  }
  if (requests & START_TWIST)
  {
    arm_mode_ = k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
    joint_based_controller_running_ = false;
    twist_commands_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    twist_controller_running_ = true;
  }
  if (requests & START_GRIPPER)
  {
    gripper_command_position_ = gripper_position_;
    gripper_controller_running_ = true;
  }
  if (requests & START_FAULT)
  {
    fault_controller_running_ = true;
  }

  writeCommandInterfaces();
}

bool KortexMultiInterfaceHardware::clearFaults()
{
  try
  {
    kortex_->base.ClearFaults();
  }
  catch (k_api::KDetailedException & ex)
  {
    RCLCPP_WARN(get_logger(), "Could not clear the robot faults: %s", ex.what());
  }
  // The arm state changes a short time after ClearFaults
  constexpr int MAX_CHECKS = 100;
  for (int i = 0; i < MAX_CHECKS; ++i)
  {
    k_api::BaseCyclic::Feedback feedback;
    callWithUdpReceive([&]() { feedback = kortex_->base_cyclic.RefreshFeedback(); });
    if (!hasRobotFault(feedback))
    {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  RCLCPP_ERROR(
    get_logger(),
    "The robot is still in fault. Remove the cause (for example release the e-stop), then "
    "activate the hardware again.");
  return false;
}

CallbackReturn KortexMultiInterfaceHardware::on_activate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_INFO(get_logger(), "Activating KortexMultiInterfaceHardware...");

  // An on_deactivate() before can still set single level servoing in the worker
  if (!waitForWorker())
  {
    return CallbackReturn::ERROR;
  }
  // The worker is idle: start without an open fault reset or gripper target
  fault_reset_running_ = false;
  gripper_target_ = NO_CMD;
  gripper_target_sent_ = NO_CMD;

  // A robot fault deactivates the hardware: clear it before the activation
  if (!clearFaults())
  {
    return CallbackReturn::FAILURE;
  }
  robot_fault_ = false;

  // low level servoing on activation
  servoing_mode_hw_.set_servoing_mode(Kinova::Api::Base::LOW_LEVEL_SERVOING);
  arm_mode_ = Kinova::Api::Base::LOW_LEVEL_SERVOING;
  injectTcpFault();
  kortex_->base.SetServoingMode(servoing_mode_hw_);

  // first read
  k_api::BaseCyclic::Feedback base_feedback;
  callWithUdpReceive([&]() { base_feedback = kortex_->base_cyclic.RefreshFeedback(); });

  // Start from an empty command, so the actuator and gripper motor lists do not grow
  // with each activation
  base_command_.clear_actuators();
  base_command_.mutable_interconnect()->mutable_gripper_command()->clear_motor_cmd();

  // Add each actuator to the base_command_ and set the command to its current position
  for (std::size_t i = 0; i < actuator_count_; i++)
  {
    base_command_.add_actuators()->set_position(base_feedback.actuators(i).position());
  }

  // Initialize gripper
  float gripper_initial_position =
    base_feedback.interconnect().gripper_feedback().motor()[0].position();
  RCLCPP_INFO(get_logger(), "Gripper initial position is '%f'.", gripper_initial_position);

  // to radians
  gripper_command_position_ = gripper_initial_position / 100.0 * 0.81;
  // Default speed and force, not the values of an earlier activation
  gripper_speed_command_ = gripper_command_max_velocity_;
  gripper_force_command_ = gripper_command_max_force_;

  // Initialize interconnect command to current gripper position.
  base_command_.mutable_interconnect()->mutable_command_id()->set_identifier(0);
  gripper_motor_command_ =
    base_command_.mutable_interconnect()->mutable_gripper_command()->add_motor_cmd();
  gripper_motor_command_->set_position(gripper_initial_position);  // % position
  gripper_motor_command_->set_velocity(gripper_speed_command_);    // % speed
  gripper_motor_command_->set_force(gripper_force_command_);       // % force

  // Send a first frame
  callWithUdpReceive([&]() { base_feedback = kortex_->base_cyclic.Refresh(base_command_); });
  feedback_ = base_feedback;
  // Set some default values
  for (std::size_t i = 0; i < actuator_count_; i++)
  {
    if (std::isnan(arm_positions_[i]))
    {
      arm_positions_[i] = KortexMathUtil::wrapRadiansFromMinusPiToPi(
        KortexMathUtil::toRad(base_feedback.actuators(i).position()));  // rad
    }
    if (std::isnan(arm_velocities_[i]))
    {
      arm_velocities_[i] = 0;
    }
    if (std::isnan(arm_efforts_[i]))
    {
      arm_efforts_[i] = 0;
    }
    if (std::isnan(arm_commands_positions_[i]))
    {
      arm_commands_positions_[i] = KortexMathUtil::wrapRadiansFromMinusPiToPi(
        KortexMathUtil::toRad(base_feedback.actuators(i).position()));  // rad
    }
    if (std::isnan(arm_commands_velocities_[i]))
    {
      arm_commands_velocities_[i] = 0;
    }
    if (std::isnan(arm_commands_efforts_[i]))
    {
      arm_commands_efforts_[i] = 0;
    }
    arm_joints_control_level_[i] = integration_lvl_t::UNDEFINED;
  }
  // An activation starts without injection. After a fault deactivation, the test controller is
  // inactive and cannot clear the injection.
  clearTestInjections();
  writeStateInterfaces();
  writeCommandInterfaces();

  // Drop the replies to the requests of the inactive state: they are older than feedback_.
  // This also sets the feedback age to 0.
  newest_seq_ = sent_seq_;
  active_ = true;

  RCLCPP_INFO(get_logger(), "KortexMultiInterfaceHardware successfully activated!");
  return CallbackReturn::SUCCESS;
}

CallbackReturn KortexMultiInterfaceHardware::on_deactivate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  RCLCPP_INFO(get_logger(), "Deactivating KortexMultiInterfaceHardware...");
  active_ = false;
  // The test controller stops with the hardware and cannot clear an injection any more.
  // read() still sends a frame in each cycle of the inactive state, so a UDP delay would go on.
  clearTestInjections();

  // Set back the servoing mode to Single Level Servoing. on_deactivate() can run in the
  // real-time loop, so the worker makes the TCP call. The connection stays open until
  // on_cleanup, so the hardware can be activated again.
  arm_mode_ = k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING;
  requestWorker(LEAVE_LOW_LEVEL);

  RCLCPP_INFO(get_logger(), "KortexMultiInterfaceHardware successfully deactivated!");

  return CallbackReturn::SUCCESS;
}

return_type KortexMultiInterfaceHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!use_test_interfaces_ && !cycle_stats_.enabled())
  {
    return readFromRobot(period.seconds());
  }
  const auto start = std::chrono::steady_clock::now();
  const return_type result = readFromRobot(period.seconds());
  const auto end = std::chrono::steady_clock::now();
  if (use_test_interfaces_)
  {
    updateReadStats(start, end);
  }
  if (cycle_stats_.enabled())
  {
    cycle_stats_.addRead(start, end, {sent_seq_, replies_, caught_exceptions_.load()});
  }
  return result;
}

return_type KortexMultiInterfaceHardware::readFromRobot(double period)
{
  // Take the replies in the socket. processReceive(0) does not wait. The reply callback
  // counts each reply, so stop when a call brings no new reply.
  for (int i = 0; i < MAX_REPLIES_PER_READ; ++i)
  {
    const auto replies = replies_;
    kortex_->transport_udp.processReceive(0L);
    if (replies_ == replies)
    {
      break;
    }
  }

  test_states_[CYCLE_COUNT] += 1.0;

  // One frame goes out in each cycle, so the frames without a reply are the age in cycles
  const std::uint64_t feedback_age = sent_seq_ - newest_seq_;
  test_states_[FEEDBACK_AGE] = static_cast<double>(feedback_age);
  cycle_stats_.addFeedbackAge(feedback_age);
  test_states_[MAX_FEEDBACK_AGE] =
    std::max(test_states_[MAX_FEEDBACK_AGE], static_cast<double>(feedback_age));
  if (feedback_age > 0)
  {
    test_states_[LATE_REPLY_CYCLES] += 1.0;
  }
  test_states_[LOST_REPLIES] = std::max(
    0.0, static_cast<double>(sent_seq_ - stats_sent_seq_) -
           static_cast<double>(replies_ - stats_replies_));
  if (feedback_age > max_feedback_age_cycles_)
  {
    RCLCPP_ERROR(get_logger(), "No reply from the robot for %lu cycles.", feedback_age);
    return return_type::ERROR;
  }

  applyTestInjection();

  // read if robot is faulted
  in_fault_ = (feedback_.base().active_state() == Kinova::Api::Common::ArmState::ARMSTATE_IN_FAULT);

  // read gripper state
  readGripperState(period);

  for (std::size_t i = 0; i < actuator_count_; i++)
  {
    // read torque
    arm_efforts_[i] = feedback_.actuators(i).torque();  // N*m
    // read velocity
    arm_velocities_[i] = KortexMathUtil::toRad(feedback_.actuators(i).velocity());  // rad/sec
    // read position
    num_turns_tmp_ = 0;
    arm_positions_[i] = KortexMathUtil::wrapRadiansFromMinusPiToPi(
      KortexMathUtil::toRad(feedback_.actuators(i).position()),
      num_turns_tmp_);  // rad

    in_fault_ += (feedback_.actuators(i).fault_bank_a() + feedback_.actuators(i).fault_bank_b());

    // TODO(livanov93): separate warnings into another variable to expose it via fault controller
    //       feedback_.actuators(i).warning_bank_a() + feedback_.actuators(i).warning_bank_b());
  }

  // add all base's faults and warnings into series
  in_fault_ += (feedback_.base().fault_bank_a() + feedback_.base().fault_bank_b());

  // TODO(livanov93): separate warnings into another variable to expose it via fault controller
  //     + feedback_.base().warning_bank_a() + feedback_.base().warning_bank_b());

  // add mode that can't be easily reached
  in_fault_ += (feedback_.base().active_state() == k_api::Common::ARMSTATE_SERVOING_READY);
  robot_fault_ = hasRobotFault(feedback_);
  if (robot_fault_ && !fault_reset_running_)
  {
    // Set here: write() deactivates the controllers in this cycle, the states are published now
    setWriteBranch(WriteBranch::FAULT_DEACTIVATE);
    checkTestReaction();
  }

  test_states_[ARM_STATE] = static_cast<double>(feedback_.base().active_state());
  test_states_[SERVOING_MODE] = static_cast<double>(arm_mode_.load());
  test_states_[CAUGHT_EXCEPTIONS] = static_cast<double>(caught_exceptions_.load());

  writeStateInterfaces();

  // Apply a controller switch with the measured position from this cycle
  const std::uint32_t switch_requests = switch_requests_.exchange(0);
  if (switch_requests != 0)
  {
    applySwitch(switch_requests);
  }

  // In the inactive state write() does not run, so request the next feedback here
  if (!active_)
  {
    requestCyclicFeedback();
  }
  return return_type::OK;
}

void KortexMultiInterfaceHardware::readGripperState(double period)
{
  if (!use_internal_bus_gripper_comm_)
  {
    return;
  }
  // max joint angle = 0.81 for robotiq_2f_85
  // TODO(anyone) read in as parameter from kortex_controllers.yaml
  const double position =
    feedback_.interconnect().gripper_feedback().motor()[0].position() / 100.0 * 0.81;  // rad

  // The robot does not send a gripper velocity in rad/s. Without it, the gripper controller
  // detects a stall after stall_timeout, also while the gripper moves.
  gripper_time_since_change_ =
    std::min(gripper_time_since_change_ + period, GRIPPER_STOPPED_TIMEOUT);
  if (std::isnan(gripper_position_))
  {
    gripper_velocity_ = 0.0;
    gripper_time_since_change_ = 0.0;
  }
  else if (position != gripper_position_ && gripper_time_since_change_ > 0.0)
  {
    gripper_velocity_ = (position - gripper_position_) / gripper_time_since_change_;  // rad/s
    gripper_time_since_change_ = 0.0;
  }
  else if (gripper_time_since_change_ >= GRIPPER_STOPPED_TIMEOUT)
  {
    gripper_velocity_ = 0.0;
  }
  gripper_position_ = position;
}

void KortexMultiInterfaceHardware::writeStateInterfaces()
{
  for (std::size_t i = 0; i < state_handles_.size(); ++i)
  {
    // Do not wait for the lock in the real-time loop
    set_state(state_handles_[i], *state_values_[i].second, false);
  }
}

void KortexMultiInterfaceHardware::readCommandInterfaces()
{
  for (std::size_t i = 0; i < command_handles_.size(); ++i)
  {
    // Do not wait for the lock in the real-time loop. On failure the last value stays.
    get_command(command_handles_[i], *command_values_[i].second, false);
  }
}

void KortexMultiInterfaceHardware::writeCommandInterfaces()
{
  for (std::size_t i = 0; i < command_handles_.size(); ++i)
  {
    set_command(command_handles_[i], *command_values_[i].second, false);
  }
}

return_type KortexMultiInterfaceHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!use_test_interfaces_ && !cycle_stats_.enabled())
  {
    return writeToRobot();
  }
  const auto start = std::chrono::steady_clock::now();
  const return_type result = writeToRobot();
  const auto end = std::chrono::steady_clock::now();
  test_states_[MAX_WRITE_US] = std::max(test_states_[MAX_WRITE_US], elapsedUs(start, end));
  if (cycle_stats_.enabled())
  {
    cycle_stats_.addWrite(start, end);
  }
  return result;
}

return_type KortexMultiInterfaceHardware::writeToRobot()
{
  readCommandInterfaces();

  // Fault reset: the worker makes the TCP calls, the result goes to the controller when ready
  if (!std::isnan(reset_fault_cmd_) && fault_controller_running_ && !fault_reset_running_)
  {
    reset_fault_cmd_ = NO_CMD;
    set_command(reset_fault_cmd_handle_, reset_fault_cmd_, false);
    fault_reset_mode_ = arm_mode_.load();
    fault_reset_result_ = NO_CMD;
    fault_reset_running_ = true;
    requestWorker(FAULT_RESET);
  }
  if (fault_reset_running_)
  {
    const double result = fault_reset_result_;
    if (std::isnan(result))
    {
      // The base is in single level during the reset: send no commands
      setWriteBranch(WriteBranch::FAULT_RESET);
      requestCyclicFeedback();
      checkTestReaction();
      return return_type::OK;
    }
    reset_fault_async_success_ = result;
    set_command(reset_fault_async_success_handle_, reset_fault_async_success_, false);
    fault_reset_running_ = false;
  }

  // A robot fault deactivates the hardware and so stops the controllers. The next activation
  // clears the fault and starts the controllers from the measured position: no jump.
  if (robot_fault_)
  {
    RCLCPP_ERROR(get_logger(), "Robot fault: the hardware is deactivated.");
    return return_type::DEACTIVATE;
  }

  if (in_fault_ == 0.0)
  {
    if (arm_mode_ == k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING)
    {
      // Twist controller active
      if (twist_controller_running_)
      {
        setWriteBranch(WriteBranch::TWIST);
        // Twist mode is not real-time compatible for now: SendTwistCommand is a blocking TCP call.
        sendTwistCommand();
      }
      else
      {
        setWriteBranch(WriteBranch::SINGLE_LEVEL_IDLE);
        // Keep alive mode - no controller active
        RCLCPP_DEBUG(get_logger(), "No controller active in SINGLE_LEVEL_SERVOING mode!");
      }

      // gripper control
      sendGripperCommand(
        arm_mode_, gripper_command_position_, gripper_speed_command_, gripper_force_command_);
      // read after write in twist mode
      requestCyclicFeedback();
    }
    else if (
      (arm_mode_ == k_api::Base::ServoingMode::LOW_LEVEL_SERVOING) &&
      (feedback_.base().active_state() == k_api::Common::ARMSTATE_SERVOING_LOW_LEVEL))
    {
      // Per joint controller active

      // gripper control
      sendGripperCommand(
        arm_mode_, gripper_command_position_, gripper_speed_command_, gripper_force_command_);

      if (joint_based_controller_running_)
      {
        setWriteBranch(WriteBranch::JOINT);
        // send commands to the joints
        sendJointCommands();
      }
      else if (gripper_controller_running_ && use_internal_bus_gripper_comm_)
      {
        setWriteBranch(WriteBranch::GRIPPER_ONLY);
        // The gripper command goes in the same frame as the joint commands
        sendHoldCommand();
      }
      else
      {
        setWriteBranch(WriteBranch::LOW_LEVEL_IDLE);
        // Keep alive mode - no controller active
        requestCyclicFeedback();
        // RCLCPP_DEBUG(get_logger(), "No controller active in LOW_LEVEL_SERVOING mode !");
      }
    }
    else
    {
      setWriteBranch(WriteBranch::UNSUPPORTED_STATE);
      // Keep alive mode - no controller active
      requestCyclicFeedback();
      RCLCPP_DEBUG(
        get_logger(),
        "Fault was not recognized on the robot but combination of Control Mode and Active State "
        "are not supported!");
    }
  }
  else
  {
    // this is needed when the robot was faulted
    // so we can internally conclude it is not faulted anymore
    setWriteBranch(WriteBranch::IN_FAULT);
    requestCyclicFeedback();
  }

  checkTestReaction();
  return return_type::OK;
}

void KortexMultiInterfaceHardware::prepareCommands()
{  // update the command for each joint
  for (size_t i = 0; i < actuator_count_; i++)
  {
    // set command per joint
    cmd_degrees_tmp_ = static_cast<float>(
      KortexMathUtil::wrapDegreesFromZeroTo360(KortexMathUtil::toDeg(arm_commands_positions_[i])));
    cmd_vel_tmp_ = static_cast<float>(KortexMathUtil::toDeg(arm_commands_velocities_[i]));

    base_command_.mutable_actuators(static_cast<int>(i))->set_position(cmd_degrees_tmp_);
    // Velocity command interface not implemented properly in the kortex api
    // base_command_.mutable_actuators(i)->set_velocity(cmd_vel_tmp_);
    base_command_.mutable_actuators(static_cast<int>(i))->set_command_id(base_command_.frame_id());
  }
}

void KortexMultiInterfaceHardware::sendJointCommands()
{
  // identifier++
  incrementId();

  prepareCommands();

  sendCyclicCommand();
}

void KortexMultiInterfaceHardware::sendHoldCommand()
{
  incrementId();
  // Keep the joint positions of the last frame: the actuators already hold them, so the arm does
  // not move. Only the gripper command changes.
  for (int i = 0; i < base_command_.actuators_size(); ++i)
  {
    base_command_.mutable_actuators(i)->set_command_id(base_command_.frame_id());
  }
  sendCyclicCommand();
}

void KortexMultiInterfaceHardware::sendCyclicCommand()
{
  // Count the frame also when the call fails: a frame without a reply ages the feedback
  const std::uint64_t seq = ++sent_seq_;
  try
  {
    injectUdpFault();
    kortex_->base_cyclic.Refresh_callback(base_command_, replyCallback(seq));
  }
  catch (const std::exception & ex)
  {
    ++caught_exceptions_;
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000, "Could not send the command: %s", ex.what());
  }
}

void KortexMultiInterfaceHardware::requestCyclicFeedback()
{
  const std::uint64_t seq = ++sent_seq_;
  try
  {
    injectUdpFault();
    kortex_->base_cyclic.RefreshFeedback_callback(replyCallback(seq));
  }
  catch (const std::exception & ex)
  {
    ++caught_exceptions_;
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000, "Could not request the feedback: %s", ex.what());
  }
}

std::function<void(const k_api::Error &, const k_api::BaseCyclic::Feedback &)>
KortexMultiInterfaceHardware::replyCallback(std::uint64_t seq)
{
  // Runs in read(), in processReceive(). Keep only the newest reply.
  return [this, seq](const k_api::Error & error, const k_api::BaseCyclic::Feedback & feedback)
  {
    ++replies_;
    // On time, the reply to the frame of the last write() comes in the next read()
    if (seq < sent_seq_)
    {
      test_states_[LATE_REPLIES] += 1.0;
      test_states_[MAX_REPLY_DELAY_CYCLES] =
        std::max(test_states_[MAX_REPLY_DELAY_CYCLES], static_cast<double>(sent_seq_ - seq));
      cycle_stats_.addLateReply(sent_seq_ - seq);
    }
    if (error.error_code() == k_api::ERROR_NONE && seq > newest_seq_)
    {
      feedback_ = feedback;
      newest_seq_ = seq;
    }
  };
}

void KortexMultiInterfaceHardware::incrementId()
{
  // Incrementing identifier ensures actuators can reject out of time frames
  base_command_.set_frame_id(base_command_.frame_id() + 1);
  if (base_command_.frame_id() > 65535) base_command_.set_frame_id(0);
}

void KortexMultiInterfaceHardware::sendGripperCommand(
  k_api::Base::ServoingMode arm_mode, double position, double velocity, double force)
{
  if (gripper_controller_running_ && !std::isnan(position) && use_internal_bus_gripper_comm_)
  {
    if (arm_mode == k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING)
    {
      // TCP call: the worker sends it. This values needs to be between 0 and 1.
      const double target = position / 0.81;
      if (target != gripper_target_)
      {
        gripper_target_ = target;
        requestWorker(SEND_GRIPPER);
      }
    }
    else if (arm_mode == k_api::Base::ServoingMode::LOW_LEVEL_SERVOING)
    {
      // % open/closed, this values needs to be between 0 and 100
      gripper_motor_command_->set_position(static_cast<float>(position / 0.81 * 100.0));
      // % gripper speed between 0 and 100 percent
      gripper_motor_command_->set_velocity(static_cast<float>(velocity));
      // % max force threshold, between 0 and 100
      gripper_motor_command_->set_force(static_cast<float>(force));
    }
  }
}

void KortexMultiInterfaceHardware::sendTwistCommand()
{
  k_api_twist_->set_linear_x(static_cast<float>(twist_commands_[0]));
  k_api_twist_->set_linear_y(static_cast<float>(twist_commands_[1]));
  k_api_twist_->set_linear_z(static_cast<float>(twist_commands_[2]));
  k_api_twist_->set_angular_x(static_cast<float>(twist_commands_[3]));
  k_api_twist_->set_angular_y(static_cast<float>(twist_commands_[4]));
  k_api_twist_->set_angular_z(static_cast<float>(twist_commands_[5]));
  injectTcpFault();
  kortex_->base.SendTwistCommand(k_api_twist_command_);
}

void KortexMultiInterfaceHardware::clearTestInjections()
{
  test_commands_.fill(std::numeric_limits<double>::quiet_NaN());
  test_commands_last_.fill(std::numeric_limits<double>::quiet_NaN());
  remaining_udp_exceptions_ = 0;
  remaining_udp_delay_frames_ = 0;
}

void KortexMultiInterfaceHardware::applyTestInjection()
{
  if (!use_test_interfaces_)
  {
    return;
  }

  // A changed test command marks the injection cycle and arms its exception counter
  bool changed = false;
  for (std::size_t i = 0; i < TEST_COMMAND_COUNT; ++i)
  {
    if (isSameValue(test_commands_[i], test_commands_last_[i]))
    {
      continue;
    }
    test_commands_last_[i] = test_commands_[i];
    if (i == RESET_STATS)
    {
      resetStats();
      continue;
    }
    changed = true;
    const int count = std::isnan(test_commands_[i]) ? 0 : static_cast<int>(test_commands_[i]);
    if (i == INJECT_UDP_EXCEPTION)
    {
      remaining_udp_exceptions_ = count;
    }
    else if (i == INJECT_UDP_DELAY_US)
    {
      remaining_udp_delay_frames_ = count > 0 ? UDP_DELAY_FRAMES : 0;
    }
    else if (i == INJECT_TCP_EXCEPTION)
    {
      remaining_tcp_exceptions_ = count;
    }
  }
  if (changed)
  {
    test_states_[INJECT_CYCLE] = test_states_[CYCLE_COUNT];
    test_states_[REACT_CYCLE] = std::numeric_limits<double>::quiet_NaN();
    branch_at_injection_ = static_cast<WriteBranch>(test_states_[WRITE_BRANCH]);
    caught_exceptions_at_injection_ = static_cast<double>(caught_exceptions_.load());
  }

  // Override the feedback before read() evaluates it
  const double arm_state = test_commands_[INJECT_ARM_STATE];
  if (!std::isnan(arm_state) && k_api::Common::ArmState_IsValid(static_cast<int>(arm_state)))
  {
    feedback_.mutable_base()->set_active_state(
      static_cast<k_api::Common::ArmState>(static_cast<int>(arm_state)));
  }
  const double actuator_fault = test_commands_[INJECT_ACTUATOR_FAULT];
  if (!std::isnan(actuator_fault) && feedback_.actuators_size() > 0)
  {
    feedback_.mutable_actuators(0)->set_fault_bank_a(static_cast<std::uint32_t>(actuator_fault));
  }
  const double base_fault = test_commands_[INJECT_BASE_FAULT];
  if (!std::isnan(base_fault))
  {
    feedback_.mutable_base()->set_fault_bank_a(static_cast<std::uint32_t>(base_fault));
  }
}

void KortexMultiInterfaceHardware::injectUdpFault()
{
  if (!use_test_interfaces_)
  {
    return;
  }

  const double delay_us = test_commands_[INJECT_UDP_DELAY_US];
  if (remaining_udp_delay_frames_ > 0 && !std::isnan(delay_us) && delay_us > 0.0)
  {
    --remaining_udp_delay_frames_;
    // Busy wait: a late frame keeps the real-time thread busy
    const auto end =
      std::chrono::steady_clock::now() + std::chrono::microseconds(static_cast<int64_t>(delay_us));
    while (std::chrono::steady_clock::now() < end)
    {
    }
  }
  if (remaining_udp_exceptions_ > 0)
  {
    --remaining_udp_exceptions_;
    throw k_api::KDetailedException(
      k_api::KError(k_api::ERROR_PROTOCOL_CLIENT, k_api::METHOD_TIMEOUT, "Injected UDP fault"));
  }
}

void KortexMultiInterfaceHardware::injectTcpFault()
{
  if (!use_test_interfaces_)
  {
    return;
  }
  // The real-time loop arms the counter, the worker and the transitions use it
  int remaining = remaining_tcp_exceptions_.load();
  while (remaining > 0 &&
         !remaining_tcp_exceptions_.compare_exchange_weak(remaining, remaining - 1))
  {
  }
  if (remaining > 0)
  {
    throw k_api::KDetailedException(
      k_api::KError(k_api::ERROR_PROTOCOL_CLIENT, k_api::METHOD_TIMEOUT, "Injected TCP fault"));
  }
}

void KortexMultiInterfaceHardware::setWriteBranch(WriteBranch branch)
{
  test_states_[WRITE_BRANCH] = static_cast<double>(branch);
  if (branch == WriteBranch::IN_FAULT || branch == WriteBranch::UNSUPPORTED_STATE)
  {
    test_states_[FAULT_CYCLES] += 1.0;
  }
}

void KortexMultiInterfaceHardware::resetStats()
{
  for (std::size_t i = MAX_FEEDBACK_AGE; i < TEST_STATE_COUNT; ++i)
  {
    test_states_[i] = 0.0;
  }
  stats_sent_seq_ = sent_seq_;
  stats_replies_ = replies_;
  last_read_start_ = {};
}

void KortexMultiInterfaceHardware::updateReadStats(
  std::chrono::steady_clock::time_point start, std::chrono::steady_clock::time_point end)
{
  test_states_[MAX_READ_US] = std::max(test_states_[MAX_READ_US], elapsedUs(start, end));
  if (last_read_start_ != std::chrono::steady_clock::time_point{})
  {
    const double period_us = elapsedUs(last_read_start_, start);
    test_states_[MAX_PERIOD_US] = std::max(test_states_[MAX_PERIOD_US], period_us);
    if (period_us > overrun_period_us_)
    {
      test_states_[OVERRUN_CYCLES] += 1.0;
    }
  }
  last_read_start_ = start;
}

void KortexMultiInterfaceHardware::checkTestReaction()
{
  if (
    !use_test_interfaces_ || std::isnan(test_states_[INJECT_CYCLE]) ||
    !std::isnan(test_states_[REACT_CYCLE]))
  {
    return;
  }
  if (
    test_states_[WRITE_BRANCH] != static_cast<double>(branch_at_injection_) ||
    static_cast<double>(caught_exceptions_.load()) != caught_exceptions_at_injection_)
  {
    test_states_[REACT_CYCLE] = test_states_[CYCLE_COUNT];
  }
}

}  // namespace kortex_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  kortex_driver::KortexMultiInterfaceHardware, hardware_interface::SystemInterface)
