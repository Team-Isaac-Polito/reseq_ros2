// Tests of the RESE.Q hardware interface on a virtual CAN FD bus (vcan0).
//
// The test plays the module firmware on a raw SocketCAN socket: it answers the handshake,
// sends feedback frames and checks the frames written by the hardware interface. The expected
// behaviour comes from the Outline pages "RESE.Q Hardware Interface" and "CAN bus protocol".
//
// vcan0 must exist with a CAN FD MTU, see the Testing section of the repository README.
// Without it the tests are skipped, unless RESEQ_REQUIRE_VCAN is set (as in CI), in which
// case they fail.

#include <gtest/gtest.h>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "reseq_hardware/reseq.hpp"

using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{

constexpr char IFACE[] = "vcan0";

// Addresses: central node 0x00, MK2 modules 0x2X (CAN bus protocol)
constexpr uint8_t CENTRAL = 0x00;
constexpr uint8_t MOD1 = 0x21;
constexpr uint8_t MOD2 = 0x22;

// PDU formats (CAN bus protocol)
constexpr uint8_t MOTOR_SETPOINT = 0x21;
constexpr uint8_t MOTOR_FEEDBACK = 0x22;
constexpr uint8_t YAW_FEEDBACK = 0x32;
constexpr uint8_t PITCH_FEEDBACK = 0x34;
constexpr uint8_t BEAK_SETPOINT = 0x5B;
constexpr uint8_t JOINT_SETPOINT = 0x61;
constexpr uint8_t TORQUE_ENABLE = 0x74;
constexpr uint8_t LED_BRIGHTNESS = 0x75;
constexpr uint8_t IMU_ACCEL = 0x92;
constexpr uint8_t IMU_GYRO = 0x93;

constexpr double RPM_TO_RAD_S = 0.104719;
constexpr double DEG_TO_RAD = 0.017453;
// ISM330DLC / LSM6DSL datasheet sensitivities: 0.061 mg/LSB at ±2 g, 4.375 mdps/LSB at 125 dps
constexpr double ACCEL_LSB = 0.061e-3 * 9.80665;
constexpr double GYRO_LSB = 0.004375 * M_PI / 180.0;

constexpr auto WRITE_PERIOD = 90ms;  // just above the 80 ms command cycle

/// 29-bit identifier: PF << 16 | PS << 8 | SA
constexpr uint32_t can_id(uint8_t pf, uint8_t ps, uint8_t sa)
{
  return (static_cast<uint32_t>(pf) << 16) | (static_cast<uint32_t>(ps) << 8) | sa;
}

/// Command from the central node to a module
constexpr uint32_t to_module(uint8_t msg_id, uint8_t mod_id)
{
  return can_id(msg_id, mod_id, CENTRAL);
}

/// Feedback from a module to the central node
constexpr uint32_t from_module(uint8_t msg_id, uint8_t mod_id)
{
  return can_id(msg_id, CENTRAL, mod_id);
}

// Payloads are little-endian, like the hosts these tests run on (x86-64, aarch64)
// from float/int16_t vector to a vector of bytes, for sending on the CAN bus
std::vector<uint8_t> floats(std::initializer_list<float> values)
{
  std::vector<uint8_t> out(values.size() * sizeof(float));
  std::memcpy(out.data(), values.begin(), out.size());
  return out;
}

std::vector<uint8_t> int16s(std::initializer_list<int16_t> values)
{
  std::vector<uint8_t> out(values.size() * sizeof(int16_t));
  std::memcpy(out.data(), values.begin(), out.size());
  return out;
}

float float_at(const canfd_frame & frame, size_t offset)
{
  float value;
  std::memcpy(&value, frame.data + offset, sizeof(value));
  return value;
}

/// Module firmware stand-in: a raw CAN FD socket on the same interface as the hardware interface.
class FakeFirmware
{
public:
  explicit FakeFirmware(const std::string & ifname)
  {
    sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_ < 0) {
      return;
    }
    int enable_fd = 1;
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(if_nametoindex(ifname.c_str()));
    if (setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) < 0 ||
      bind(sock_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
    {
      close(sock_);
      sock_ = -1;
    }
  }

  ~FakeFirmware()
  {
    stop_handshake();
    if (sock_ >= 0) {
      close(sock_);
    }
  }

  FakeFirmware(const FakeFirmware &) = delete;
  FakeFirmware & operator=(const FakeFirmware &) = delete;

  bool ok() const {return sock_ >= 0;}

  bool send(uint32_t id, const std::vector<uint8_t> & payload)
  {
    canfd_frame frame{};
    frame.can_id = id | CAN_EFF_FLAG;
    frame.len = static_cast<uint8_t>(payload.size());
    std::memcpy(frame.data, payload.data(), payload.size());
    return write(sock_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
  }

  /// Every frame received within the window (or already queued).
  std::vector<canfd_frame> receive_all(std::chrono::milliseconds window)
  {
    std::vector<canfd_frame> frames;
    const auto deadline = std::chrono::steady_clock::now() + window;
    while (true) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now()).count();
      pollfd pfd{sock_, POLLIN, 0};
      if (poll(&pfd, 1, static_cast<int>(std::max<int64_t>(left, 0))) <= 0) {
        break;
      }
      canfd_frame frame{};
      const ssize_t n = read(sock_, &frame, sizeof(frame));
      if (n == CAN_MTU || n == CANFD_MTU) {
        frames.push_back(frame);
      }
    }
    return frames;
  }

  /// Frames with the given identifier received within the window.
  std::vector<canfd_frame> receive(uint32_t id, std::chrono::milliseconds window = 30ms)
  {
    std::vector<canfd_frame> matching;
    for (const canfd_frame & frame : receive_all(window)) {
      if ((frame.can_id & CAN_EFF_MASK) == id) {
        matching.push_back(frame);
      }
    }
    return matching;
  }

  void drain() {receive_all(0ms);}

  /// Keep sending the motor feedback the hardware interface waits for during the handshake.
  void start_handshake(std::vector<uint8_t> modules)
  {
    stop_handshake();
    handshaking_ = true;
    handshake_thread_ = std::thread(
      [this, modules]() {
        while (handshaking_) {
          for (uint8_t mod : modules) {
            send(from_module(MOTOR_FEEDBACK, mod), floats({0.0f, 0.0f}));
          }
          std::this_thread::sleep_for(20ms);
        }
      });
  }

  void stop_handshake()
  {
    handshaking_ = false;
    if (handshake_thread_.joinable()) {
      handshake_thread_.join();
    }
  }

private:
  int sock_ = -1;
  std::atomic<bool> handshaking_ = false;
  std::thread handshake_thread_;
};

/// Two MK2 modules, with the interfaces declared by reseq_description for the real robot.
std::string robot_urdf(const std::string & ifname)
{
  std::string joints;
  for (int m = 1; m <= 2; m++) {
    const std::string mod = "mod" + std::to_string(m) + "__";
    for (const char * wheel : {"left_front_wheel", "right_front_wheel"}) {
      joints += "<joint name=\"" + mod + wheel + "\">"
        "<state_interface name=\"velocity\"/></joint>";
    }
    for (const char * wheel : {"left_back_wheel", "right_back_wheel"}) {
      joints += "<joint name=\"" + mod + wheel + "\"><command_interface name=\"velocity\"/>"
        "<state_interface name=\"velocity\"/></joint>";
    }
  }
  for (const char * joint : {"mod2__yaw_joint", "mod2__pitch_joint"}) {
    joints += std::string("<joint name=\"") + joint + "\"><command_interface name=\"position\"/>"
      "<state_interface name=\"position\"/></joint>";
  }

  std::string imu = "<sensor name=\"imu1\">";
  for (const char * field : {"orientation.x", "orientation.y", "orientation.z", "orientation.w",
      "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
      "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"})
  {
    imu += std::string("<state_interface name=\"") + field + "\"/>";
  }
  imu += "</sensor>";

  return
    "<?xml version=\"1.0\"?>"
    "<robot name=\"reseq_vcan_test\">"
    "<ros2_control name=\"ReseqHardware\" type=\"system\">"
    "<hardware>"
    "<plugin>reseq_hardware/ReseqHardware</plugin>"
    "<param name=\"num_modules\">2</param>"
    "<param name=\"can_interface\">" + ifname + "</param>"
    "<param name=\"mk_version\">mk2</param>"
    "</hardware>" +
    joints +
    "<joint name=\"mod1__beak\"><command_interface name=\"position\"/>"
    "<state_interface name=\"position\"/></joint>"
    "<gpio name=\"mod1__led\"><command_interface name=\"brightness\"/></gpio>"
    "<gpio name=\"mod2__torque\">"
    "<command_interface name=\"joint\"/>"
    "<command_interface name=\"traction\"><param name=\"initial_value\">1</param>"
    "</command_interface>"
    "<command_interface name=\"roll\"><param name=\"initial_value\">0</param>"
    "</command_interface>"
    "</gpio>" +
    imu +
    "</ros2_control>"
    "</robot>";
}

}  // namespace

class ReseqHardwareVcan : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (if_nametoindex(IFACE) == 0) {
      const std::string reason = std::string(IFACE) +
        " not found. Create it with: sudo modprobe vcan && "
        "sudo ip link add dev vcan0 type vcan && sudo ip link set vcan0 mtu 72 && "
        "sudo ip link set up vcan0";
      if (std::getenv("RESEQ_REQUIRE_VCAN")) {
        FAIL() << reason;
      }
      GTEST_SKIP() << reason;
    }
    firmware_ = std::make_unique<FakeFirmware>(IFACE);
    ASSERT_TRUE(firmware_->ok()) << "cannot open a CAN FD socket on " << IFACE;
    ASSERT_NO_FATAL_FAILURE(init(IFACE));
  }

  void TearDown() override
  {
    if (hw_) {
      hw_->on_cleanup(rclcpp_lifecycle::State());
    }
  }

  void init(const std::string & ifname)
  {
    const auto infos = hardware_interface::parse_control_resources_from_urdf(robot_urdf(ifname));
    ASSERT_EQ(infos.size(), 1u);
    hw_ = std::make_shared<reseq_hardware::ReseqHardware>();
    ASSERT_EQ(hw_->on_init(infos[0]), CallbackReturn::SUCCESS);
    states_.clear();
    commands_.clear();
    for (auto & state : hw_->export_state_interfaces()) {
      const std::string name = state.get_name();
      states_.emplace(name, std::move(state));
    }
    for (auto & command : hw_->export_command_interfaces()) {
      const std::string name = command.get_name();
      commands_.emplace(name, std::move(command));
    }
  }

  /// Handshake with both modules, then activate the hardware interface.
  void bring_up()
  {
    firmware_->start_handshake({MOD1, MOD2});
    const CallbackReturn configured = hw_->on_configure(rclcpp_lifecycle::State());
    firmware_->stop_handshake();
    ASSERT_EQ(configured, CallbackReturn::SUCCESS);
    ASSERT_EQ(hw_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    // Let the receive thread consume the queued handshake frames
    std::this_thread::sleep_for(100ms);
    firmware_->drain();
  }

  double state(const std::string & name) const {return states_.at(name).get_value();}

  double command(const std::string & name) const {return commands_.at(name).get_value();}

  void set_command(const std::string & name, double value) {commands_.at(name).set_value(value);}

  void read() {ASSERT_EQ(hw_->read(rclcpp::Time(), period_), return_type::OK);}

  /// Waits for the next command cycle, then writes.
  void write_cycle()
  {
    std::this_thread::sleep_for(WRITE_PERIOD);
    ASSERT_EQ(hw_->write(rclcpp::Time(), period_), return_type::OK);
  }

  /// Calls read() until the predicate holds (frames are received asynchronously).
  bool read_until(const std::function<bool()> & predicate, std::chrono::milliseconds timeout = 1s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      read();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  std::unique_ptr<FakeFirmware> firmware_;
  std::shared_ptr<reseq_hardware::ReseqHardware> hw_;
  std::map<std::string, hardware_interface::StateInterface> states_;
  std::map<std::string, hardware_interface::CommandInterface> commands_;
  const rclcpp::Duration period_ = rclcpp::Duration::from_seconds(0.01);
};

// ------------------------------------------------------------------------------------ lifecycle

TEST_F(ReseqHardwareVcan, ConfiguresWhenEveryModuleAnswersTheHandshake)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
}

TEST_F(ReseqHardwareVcan, ConfigureFailsWhenAModuleIsSilent)
{
  // Module 2 never sends its motor feedback: 3 attempts of 1 s, then the configuration fails
  firmware_->start_handshake({MOD1});
  EXPECT_EQ(hw_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
  firmware_->stop_handshake();
}

TEST_F(ReseqHardwareVcan, ConfigureFailsWithoutTheCanInterface)
{
  ASSERT_NO_FATAL_FAILURE(init("reseqnocan0"));
  EXPECT_EQ(hw_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

// ------------------------------------------------------------------------------------ read

TEST_F(ReseqHardwareVcan, MotorFeedbackIsScaledIntoTheWheelsOfItsModule)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  // 0x22: 2 × float32 RPM, left at offset 0 and right at offset 4, for front and back wheels
  ASSERT_TRUE(firmware_->send(from_module(MOTOR_FEEDBACK, MOD1), floats({100.0f, -50.0f})));
  ASSERT_TRUE(firmware_->send(from_module(MOTOR_FEEDBACK, MOD2), floats({20.0f, 30.0f})));

  ASSERT_TRUE(
    read_until(
      [this]() {
        return std::abs(state("mod2__right_back_wheel/velocity") - 30.0 * RPM_TO_RAD_S) < 1e-4;
      }));
  EXPECT_NEAR(state("mod1__left_front_wheel/velocity"), 100.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod1__left_back_wheel/velocity"), 100.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod1__right_front_wheel/velocity"), -50.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod1__right_back_wheel/velocity"), -50.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod2__left_front_wheel/velocity"), 20.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod2__right_front_wheel/velocity"), 30.0 * RPM_TO_RAD_S, 1e-4);
}

TEST_F(ReseqHardwareVcan, FeedbackOlderThan500msIsIgnored)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  ASSERT_TRUE(firmware_->send(from_module(MOTOR_FEEDBACK, MOD1), floats({100.0f, 100.0f})));
  std::this_thread::sleep_for(600ms);
  read();
  EXPECT_EQ(state("mod1__left_front_wheel/velocity"), 0.0);
  EXPECT_EQ(state("mod1__right_front_wheel/velocity"), 0.0);
}

TEST_F(ReseqHardwareVcan, ShortFrameOnlyUpdatesTheFieldsItContains)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  ASSERT_TRUE(firmware_->send(from_module(MOTOR_FEEDBACK, MOD1), floats({10.0f, 70.0f})));
  ASSERT_TRUE(
    read_until(
      [this]() {
        return std::abs(state("mod1__right_front_wheel/velocity") - 70.0 * RPM_TO_RAD_S) < 1e-4;
      }));

  // 4 bytes: the left wheels (offset 0) fit, the right wheels (offset 4) keep their value
  ASSERT_TRUE(firmware_->send(from_module(MOTOR_FEEDBACK, MOD1), floats({40.0f})));
  ASSERT_TRUE(
    read_until(
      [this]() {
        return std::abs(state("mod1__left_front_wheel/velocity") - 40.0 * RPM_TO_RAD_S) < 1e-4;
      }));
  EXPECT_NEAR(state("mod1__right_front_wheel/velocity"), 70.0 * RPM_TO_RAD_S, 1e-4);
  EXPECT_NEAR(state("mod1__right_back_wheel/velocity"), 70.0 * RPM_TO_RAD_S, 1e-4);
}

TEST_F(ReseqHardwareVcan, RawImuFramesAreConvertedToSiUnits)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  // 0x92 / 0x93: 3 × int16 (x, y, z)
  ASSERT_TRUE(firmware_->send(from_module(IMU_ACCEL, MOD1), int16s({1000, -2000, 16393})));
  ASSERT_TRUE(firmware_->send(from_module(IMU_GYRO, MOD1), int16s({800, 0, -800})));

  ASSERT_TRUE(
    read_until(
      [this]() {
        return std::abs(state("imu1/angular_velocity.x") - 800 * GYRO_LSB) < 1e-6;
      }));
  EXPECT_NEAR(state("imu1/linear_acceleration.x"), 1000 * ACCEL_LSB, 1e-6);
  EXPECT_NEAR(state("imu1/linear_acceleration.y"), -2000 * ACCEL_LSB, 1e-6);
  EXPECT_NEAR(state("imu1/linear_acceleration.z"), 9.80665, 1e-3);  // 1 g
  EXPECT_NEAR(state("imu1/angular_velocity.z"), -800 * GYRO_LSB, 1e-6);
}

// ------------------------------------------------------------------------------------ write

TEST_F(ReseqHardwareVcan, WheelSetpointsAreSentEveryCycle)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  set_command("mod1__left_back_wheel/velocity", 10.0 * RPM_TO_RAD_S);
  set_command("mod1__right_back_wheel/velocity", -5.0 * RPM_TO_RAD_S);

  for (int i = 0; i < 3; i++) {
    ASSERT_NO_FATAL_FAILURE(write_cycle());
  }
  const auto frames = firmware_->receive(to_module(MOTOR_SETPOINT, MOD1));
  ASSERT_EQ(frames.size(), 3u);  // cyclic: also the heartbeat of the firmware CAN timeout
  for (const canfd_frame & frame : frames) {
    EXPECT_TRUE(frame.can_id & CAN_EFF_FLAG) << "29-bit identifier expected";
    EXPECT_EQ(frame.len, 8);
    EXPECT_NEAR(float_at(frame, 0), 10.0f, 1e-3);
    EXPECT_NEAR(float_at(frame, 4), -5.0f, 1e-3);
  }
}

TEST_F(ReseqHardwareVcan, WritesAreThrottledTo80ms)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  std::this_thread::sleep_for(WRITE_PERIOD);
  for (int i = 0; i < 5; i++) {
    ASSERT_EQ(hw_->write(rclcpp::Time(), period_), return_type::OK);
  }
  EXPECT_EQ(firmware_->receive(to_module(MOTOR_SETPOINT, MOD1)).size(), 1u);

  ASSERT_NO_FATAL_FAILURE(write_cycle());
  EXPECT_EQ(firmware_->receive(to_module(MOTOR_SETPOINT, MOD1)).size(), 1u);
}

TEST_F(ReseqHardwareVcan, PositionSetpointsWaitForTheFirstFeedback)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  EXPECT_TRUE(firmware_->receive(to_module(JOINT_SETPOINT, MOD2)).empty())
    << "joint setpoint sent before the joint position was known";

  // 0x32: yaw in degrees, 0x34: pitch in radians
  ASSERT_TRUE(firmware_->send(from_module(YAW_FEEDBACK, MOD2), floats({10.0f})));
  ASSERT_TRUE(firmware_->send(from_module(PITCH_FEEDBACK, MOD2), floats({0.2f})));
  ASSERT_TRUE(
    read_until(
      [this]() {
        return std::abs(std::abs(state("mod2__yaw_joint/position")) - 10.0 * DEG_TO_RAD) < 1e-4 &&
        std::abs(std::abs(state("mod2__pitch_joint/position")) - 0.2) < 1e-6;
      }));

  // Seeding: the joints start from where they are instead of jumping to 0
  const double yaw = state("mod2__yaw_joint/position");
  const double pitch = state("mod2__pitch_joint/position");
  EXPECT_EQ(command("mod2__yaw_joint/position"), yaw);
  EXPECT_EQ(command("mod2__pitch_joint/position"), pitch);

  ASSERT_NO_FATAL_FAILURE(write_cycle());
  const auto frames = firmware_->receive(to_module(JOINT_SETPOINT, MOD2));
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_NEAR(float_at(frames[0], 0), yaw, 1e-6);
  EXPECT_NEAR(float_at(frames[0], 4), pitch, 1e-6);
}

// ------------------------------------------------------------------------------------ on change

TEST_F(ReseqHardwareVcan, OnChangeCommandsAreNotSentBeforeAValueExists)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  EXPECT_TRUE(std::isnan(command("mod1__led/brightness")));
  EXPECT_TRUE(std::isnan(command("mod1__beak/position")));
  EXPECT_TRUE(std::isnan(command("mod2__torque/joint")));

  for (int i = 0; i < 3; i++) {
    ASSERT_NO_FATAL_FAILURE(write_cycle());
  }
  const auto frames = firmware_->receive_all(30ms);
  for (uint32_t id : {to_module(LED_BRIGHTNESS, MOD1), to_module(BEAK_SETPOINT, MOD1),
      to_module(TORQUE_ENABLE, MOD2)})
  {
    EXPECT_EQ(
      std::count_if(
        frames.begin(), frames.end(),
        [id](const canfd_frame & f) {return (f.can_id & CAN_EFF_MASK) == id;}),
      0) << std::hex << "unexpected frame 0x" << id;
  }
}

TEST_F(ReseqHardwareVcan, LedBrightnessIsSentOnlyWhenItChanges)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  const uint32_t led = to_module(LED_BRIGHTNESS, MOD1);

  set_command("mod1__led/brightness", 125.0);
  for (int i = 0; i < 3; i++) {
    ASSERT_NO_FATAL_FAILURE(write_cycle());
  }
  auto frames = firmware_->receive(led);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].len, 1);
  EXPECT_EQ(frames[0].data[0], 125);

  set_command("mod1__led/brightness", 0.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  frames = firmware_->receive(led);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data[0], 0);

  // uint8: 0 = off, 255 = max
  set_command("mod1__led/brightness", 300.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  frames = firmware_->receive(led);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data[0], 255);

  EXPECT_TRUE(firmware_->receive(to_module(LED_BRIGHTNESS, MOD2)).empty()) << "MOD1 only";
}

TEST_F(ReseqHardwareVcan, BeakIsResentOnlyWhenTheEncodedValueChanges)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  const uint32_t beak = to_module(BEAK_SETPOINT, MOD1);
  auto beak_value = [](const canfd_frame & frame) {
      int32_t value;
      std::memcpy(&value, frame.data, sizeof(value));
      return value;
    };

  set_command("mod1__beak/position", 1.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  auto frames = firmware_->receive(beak);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(beak_value(frames[0]), 1);

  // Every frame restarts the beak motion: 0.8 still rounds to "open", so nothing is sent
  set_command("mod1__beak/position", 0.8);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  EXPECT_TRUE(firmware_->receive(beak).empty());

  set_command("mod1__beak/position", 0.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  frames = firmware_->receive(beak);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(beak_value(frames[0]), 0);
}

TEST_F(ReseqHardwareVcan, TorqueWordCombinesTheMotorGroups)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  const uint32_t torque = to_module(TORQUE_ENABLE, MOD2);

  // traction (bits 0-1) starts enabled, roll (bit 4) disabled, joint (bits 2-3) from the switch
  set_command("mod2__torque/joint", 1.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  auto frames = firmware_->receive(torque);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].len, 2);
  EXPECT_EQ(frames[0].data[0], 0x0F);  // switch down
  EXPECT_EQ(frames[0].data[1], 0x00);

  set_command("mod2__torque/joint", 0.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  frames = firmware_->receive(torque);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data[0], 0x03);  // switch up
  EXPECT_EQ(frames[0].data[1], 0x00);

  EXPECT_TRUE(firmware_->receive(to_module(TORQUE_ENABLE, MOD1)).empty())
    << "MOD1 torque is not exposed";
}

TEST_F(ReseqHardwareVcan, OnChangeCommandsAreResentAfterReconfiguration)
{
  ASSERT_NO_FATAL_FAILURE(bring_up());
  const uint32_t led = to_module(LED_BRIGHTNESS, MOD1);
  set_command("mod1__led/brightness", 125.0);
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  ASSERT_EQ(firmware_->receive(led).size(), 1u);

  // The firmware may have rebooted: the current value is sent again
  ASSERT_EQ(hw_->on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_NO_FATAL_FAILURE(bring_up());
  ASSERT_NO_FATAL_FAILURE(write_cycle());
  const auto frames = firmware_->receive(led);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data[0], 125);
}
