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
#include <initializer_list>
#include <string>
#include <thread>
#include <vector>

#include "reseq_hardware/reseq.hpp"

using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;

namespace
{


// Addresses: central node 0x00, MK2 modules 0x2X (CAN bus protocol)
constexpr uint8_t CENTRAL = 0x00;

// PDU formats (CAN bus protocol)
constexpr uint8_t MOTOR_FEEDBACK = 0x22;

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
