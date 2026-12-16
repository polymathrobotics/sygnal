// Copyright (c) 2025-present Polymath Robotics, Inc. All rights reserved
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

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#if __has_include(<catch2/catch_all.hpp>)
  #include <catch2/catch_all.hpp>
  #include <catch2/catch_approx.hpp>
using Catch::Approx;
#elif __has_include(<catch2/catch.hpp>)
  #include <catch2/catch.hpp>
#else
  #error "Catch2 headers not found. Please install Catch2 (v2 or v3)."
#endif

#include <algorithm>
#include <future>
#include <mutex>
#include <string>
#include <vector>

#include "socketcan_adapter/in_memory_can_transport.hpp"
#include "sygnal_can_interface_lib/crc8.hpp"
#include "sygnal_can_interface_lib/sygnal_interface_socketcan.hpp"
#include "sygnal_dbc/mcm_control.h"
#include "sygnal_dbc/mcm_heartbeat.h"
#include "sygnal_dbc/mcm_relay.h"

namespace
{

polymath::socketcan::CanFrame createEnableResponseFrame(uint8_t bus_id, uint8_t interface_id, uint8_t enable)
{
  uint8_t buffer[CAN_MAX_DLC] = {0};
  mcm_control_control_enable_response_t response;
  mcm_control_control_enable_response_init(&response);
  response.bus_address = bus_id;
  response.interface_id = interface_id;
  response.enable = enable;
  response.crc = 0;

  mcm_control_control_enable_response_pack(buffer, &response, sizeof(buffer));
  response.crc = polymath::sygnal::generate_crc8(buffer);
  mcm_control_control_enable_response_pack(buffer, &response, sizeof(buffer));

  std::array<unsigned char, CAN_MAX_DLC> data;
  std::copy(std::begin(buffer), std::end(buffer), data.begin());

  polymath::socketcan::CanFrame frame;
  frame.set_can_id(MCM_CONTROL_CONTROL_ENABLE_RESPONSE_FRAME_ID);
  frame.set_len(MCM_CONTROL_CONTROL_ENABLE_RESPONSE_LENGTH);
  frame.set_data(data);
  return frame;
}

polymath::socketcan::CanFrame createControlResponseFrame(uint8_t bus_id, uint8_t interface_id, float value)
{
  uint8_t buffer[CAN_MAX_DLC] = {0};
  mcm_control_control_command_response_t response;
  mcm_control_control_command_response_init(&response);
  response.bus_address = bus_id;
  response.interface_id = interface_id;
  response.count8 = 0;
  response.value = mcm_control_control_command_response_value_encode(value);
  response.crc = 0;

  mcm_control_control_command_response_pack(buffer, &response, sizeof(buffer));
  response.crc = polymath::sygnal::generate_crc8(buffer);
  mcm_control_control_command_response_pack(buffer, &response, sizeof(buffer));

  std::array<unsigned char, CAN_MAX_DLC> data;
  std::copy(std::begin(buffer), std::end(buffer), data.begin());

  polymath::socketcan::CanFrame frame;
  frame.set_can_id(MCM_CONTROL_CONTROL_COMMAND_RESPONSE_FRAME_ID);
  frame.set_len(MCM_CONTROL_CONTROL_COMMAND_RESPONSE_LENGTH);
  frame.set_data(data);
  return frame;
}

polymath::socketcan::CanFrame createRelayResponseFrame(uint8_t bus_id, uint8_t subsystem_id, uint8_t enable)
{
  uint8_t buffer[CAN_MAX_DLC] = {0};
  mcm_relay_relay_command_response_t response;
  mcm_relay_relay_command_response_init(&response);
  response.bus_address = bus_id;
  response.subsystem_id = subsystem_id;
  response.enable = enable;
  response.crc = 0;

  mcm_relay_relay_command_response_pack(buffer, &response, sizeof(buffer));
  response.crc = polymath::sygnal::generate_crc8(buffer);
  mcm_relay_relay_command_response_pack(buffer, &response, sizeof(buffer));

  std::array<unsigned char, CAN_MAX_DLC> data;
  std::copy(std::begin(buffer), std::end(buffer), data.begin());

  polymath::socketcan::CanFrame frame;
  frame.set_can_id(MCM_RELAY_RELAY_COMMAND_RESPONSE_FRAME_ID);
  frame.set_len(MCM_RELAY_RELAY_COMMAND_RESPONSE_LENGTH);
  frame.set_data(data);
  return frame;
}

polymath::socketcan::CanFrame createHeartbeatFrame(
  uint8_t bus_id, uint8_t subsystem_id, uint8_t system_state, std::array<uint8_t, 5> interface_states)
{
  uint8_t buffer[CAN_MAX_DLC] = {0};
  mcm_heartbeat_heartbeat_t heartbeat;
  mcm_heartbeat_heartbeat_init(&heartbeat);
  heartbeat.bus_address = bus_id;
  heartbeat.subsystem_id = subsystem_id;
  heartbeat.system_state = system_state;
  heartbeat.interface0_state = interface_states[0];
  heartbeat.interface1_state = interface_states[1];
  heartbeat.interface2_state = interface_states[2];
  heartbeat.interface3_state = interface_states[3];
  heartbeat.interface4_state = interface_states[4];
  heartbeat.interface5_state = 0;
  heartbeat.interface6_state = 0;
  heartbeat.overall_interface_state = 0;
  heartbeat.count16 = 0;
  heartbeat.crc = 0;

  mcm_heartbeat_heartbeat_pack(buffer, &heartbeat, sizeof(buffer));
  heartbeat.crc = polymath::sygnal::generate_crc8(buffer);
  mcm_heartbeat_heartbeat_pack(buffer, &heartbeat, sizeof(buffer));

  std::array<unsigned char, CAN_MAX_DLC> data;
  std::copy(std::begin(buffer), std::end(buffer), data.begin());

  polymath::socketcan::CanFrame frame;
  frame.set_can_id(MCM_HEARTBEAT_HEARTBEAT_FRAME_ID);
  frame.set_len(MCM_HEARTBEAT_HEARTBEAT_LENGTH);
  frame.set_data(data);
  return frame;
}

/// Stands in for the device on the bus: records every frame the interface sends and injects its replies.
class SimulatedBus
{
public:
  explicit SimulatedBus(polymath::socketcan::InMemoryCanTransport & transport)
  : transport_(transport)
  {
    transport_.setOnSendCallback([this](const polymath::socketcan::CanFrame & frame) {
      std::lock_guard<std::mutex> lock(mutex_);
      sent_.push_back(frame);
    });
  }

  /// Deliver a frame to the interface, as the device would.
  /// Returns false if the transport rejected it.
  bool reply(const polymath::socketcan::CanFrame & frame)
  {
    return transport_.inject(frame);
  }

  /// The frames the interface has sent so far, in order.
  std::vector<polymath::socketcan::CanFrame> sent()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return sent_;
  }

private:
  polymath::socketcan::InMemoryCanTransport & transport_;
  std::mutex mutex_;
  std::vector<polymath::socketcan::CanFrame> sent_;
};

}  // namespace

TEST_CASE("SygnalInterfaceSocketcan in-memory integration tests", "[in_memory]")
{
  auto interface_adapter = std::make_shared<polymath::socketcan::InMemoryCanTransport>();
  SimulatedBus bus(*interface_adapter);

  REQUIRE(interface_adapter->openSocket());

  const std::vector<polymath::sygnal::McmId> DEFAULT_MCM_IDS{
    {polymath::sygnal::DEFAULT_MCM_BUS_ADDRESS, 0},
    {polymath::sygnal::DEFAULT_MCM_BUS_ADDRESS, 1},
    {polymath::sygnal::SECONDARY_MCM_BUS_ADDRESS, 0},
    {polymath::sygnal::SECONDARY_MCM_BUS_ADDRESS, 1},
  };
  auto sygnal_interface =
    std::make_unique<polymath::sygnal::SygnalInterfaceSocketcan>(interface_adapter, DEFAULT_MCM_IDS);

  std::promise<void> frame_received_promise;
  std::future<void> frame_received_future = frame_received_promise.get_future();

  REQUIRE(interface_adapter->setOnReceiveCallback(
    [&sygnal_interface, &frame_received_promise](std::unique_ptr<const polymath::socketcan::CanFrame> frame) {
      sygnal_interface->parse(*frame);
      frame_received_promise.set_value();
    }));

  REQUIRE(interface_adapter->startReceptionThread());

  SECTION("Send control state command and receive response")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t interface_id = 2;
    constexpr uint8_t subsystem_id = 0;

    std::string error_message;
    auto result = sygnal_interface->sendControlStateCommand(
      bus_id, interface_id, subsystem_id, polymath::sygnal::SygnalControlState::MCM_CONTROL, true, error_message);

    REQUIRE(result.success);
    REQUIRE(result.response_future.has_value());
    {
      const auto sent = bus.sent();
      REQUIRE(sent.size() == 1);
      REQUIRE(sent[0].get_id() == MCM_CONTROL_CONTROL_ENABLE_FRAME_ID);
    }

    auto response_frame = createEnableResponseFrame(bus_id, interface_id, 1);
    REQUIRE(bus.reply(response_frame));

    auto status = result.response_future->wait_for(std::chrono::seconds(2));
    REQUIRE(status == std::future_status::ready);

    auto response = result.response_future->get();
    REQUIRE(response.response_type == polymath::sygnal::SygnalControlCommandResponseType::ENABLE);
    REQUIRE(response.bus_id == bus_id);
    REQUIRE(response.interface_id == interface_id);
    REQUIRE(response.value == 1.0);
  }

  SECTION("Send control command and receive response")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t interface_id = 3;
    constexpr uint8_t subsystem_id = 0;
    constexpr double control_value = 0.75;

    std::string error_message;
    auto result =
      sygnal_interface->sendControlCommand(bus_id, interface_id, subsystem_id, control_value, true, error_message);

    REQUIRE(result.success);
    REQUIRE(result.response_future.has_value());
    {
      const auto sent = bus.sent();
      REQUIRE(sent.size() == 1);
      REQUIRE(sent[0].get_id() == MCM_CONTROL_CONTROL_COMMAND_FRAME_ID);
    }

    auto response_frame = createControlResponseFrame(bus_id, interface_id, static_cast<float>(control_value));
    REQUIRE(bus.reply(response_frame));

    auto status = result.response_future->wait_for(std::chrono::seconds(2));
    REQUIRE(status == std::future_status::ready);

    auto response = result.response_future->get();
    REQUIRE(response.response_type == polymath::sygnal::SygnalControlCommandResponseType::CONTROL);
    REQUIRE(response.bus_id == bus_id);
    REQUIRE(response.interface_id == interface_id);
    REQUIRE(response.value == Approx(control_value).margin(0.01));
  }

  SECTION("Send relay command and receive response")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t subsystem_id = 0;
    constexpr bool relay_state = true;

    std::string error_message;
    auto result = sygnal_interface->sendRelayCommand(bus_id, subsystem_id, relay_state, true, error_message);

    REQUIRE(result.success);
    REQUIRE(result.response_future.has_value());
    {
      const auto sent = bus.sent();
      REQUIRE(sent.size() == 1);
      REQUIRE(sent[0].get_id() == MCM_RELAY_RELAY_COMMAND_FRAME_ID);
    }

    auto response_frame = createRelayResponseFrame(bus_id, subsystem_id, 1);
    REQUIRE(bus.reply(response_frame));

    auto status = result.response_future->wait_for(std::chrono::seconds(2));
    REQUIRE(status == std::future_status::ready);

    auto response = result.response_future->get();
    REQUIRE(response.response_type == polymath::sygnal::SygnalControlCommandResponseType::RELAY);
    REQUIRE(response.bus_id == bus_id);
    REQUIRE(response.interface_id == subsystem_id);
    REQUIRE(response.value == 1.0);
  }

  SECTION("Parse MCM heartbeat for subsystem 0")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t subsystem_id = 0;
    constexpr uint8_t system_state = static_cast<uint8_t>(polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    std::array<uint8_t, 5> interface_states = {1, 0, 1, 0, 1};

    auto heartbeat_frame = createHeartbeatFrame(bus_id, subsystem_id, system_state, interface_states);
    REQUIRE(bus.reply(heartbeat_frame));

    frame_received_future.wait_for(std::chrono::seconds(2));

    auto mcm0_state_opt = sygnal_interface->get_sygnal_mcm_state(bus_id, 0);
    REQUIRE(mcm0_state_opt.has_value());
    REQUIRE(mcm0_state_opt.value() == polymath::sygnal::SygnalSystemState::MCM_CONTROL);

    auto interface_states_opt = sygnal_interface->get_interface_state(bus_id, 0);
    REQUIRE(interface_states_opt.has_value());
    auto interface_states_result = interface_states_opt.value();
    REQUIRE(interface_states_result[0] == polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    REQUIRE(interface_states_result[1] == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    REQUIRE(interface_states_result[2] == polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    REQUIRE(interface_states_result[3] == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    REQUIRE(interface_states_result[4] == polymath::sygnal::SygnalSystemState::MCM_CONTROL);
  }

  SECTION("Parse MCM heartbeat for subsystem 1")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t subsystem_id = 1;
    constexpr uint8_t system_state = static_cast<uint8_t>(polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    std::array<uint8_t, 5> interface_states = {0, 1, 0, 1, 0};

    auto heartbeat_frame = createHeartbeatFrame(bus_id, subsystem_id, system_state, interface_states);
    REQUIRE(bus.reply(heartbeat_frame));

    frame_received_future.wait_for(std::chrono::seconds(2));

    auto mcm1_state_opt = sygnal_interface->get_sygnal_mcm_state(bus_id, 1);
    REQUIRE(mcm1_state_opt.has_value());
    REQUIRE(mcm1_state_opt.value() == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);

    auto interface_states_opt = sygnal_interface->get_interface_state(bus_id, 1);
    REQUIRE(interface_states_opt.has_value());
    auto interface_states_result = interface_states_opt.value();
    REQUIRE(interface_states_result[0] == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    REQUIRE(interface_states_result[1] == polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    REQUIRE(interface_states_result[2] == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    REQUIRE(interface_states_result[3] == polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    REQUIRE(interface_states_result[4] == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
  }

  SECTION("Fire and forget command (no response expected)")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t interface_id = 0;
    constexpr uint8_t subsystem_id = 0;

    std::string error_message;
    auto result = sygnal_interface->sendControlStateCommand(
      bus_id, interface_id, subsystem_id, polymath::sygnal::SygnalControlState::HUMAN_CONTROL, false, error_message);

    REQUIRE(result.success);
    REQUIRE_FALSE(result.response_future.has_value());
  }

  SECTION("Invalid interface ID returns failure")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t invalid_interface_id = 10;
    constexpr uint8_t subsystem_id = 0;

    std::string error_message;
    auto result = sygnal_interface->sendControlStateCommand(
      bus_id,
      invalid_interface_id,
      subsystem_id,
      polymath::sygnal::SygnalControlState::MCM_CONTROL,
      true,
      error_message);

    REQUIRE_FALSE(result.success);
    REQUIRE_FALSE(error_message.empty());
  }

  SECTION("Invalid subsystem ID returns failure")
  {
    constexpr uint8_t bus_id = 1;
    constexpr uint8_t interface_id = 0;
    constexpr uint8_t invalid_subsystem_id = 5;

    std::string error_message;
    auto result = sygnal_interface->sendControlStateCommand(
      bus_id,
      interface_id,
      invalid_subsystem_id,
      polymath::sygnal::SygnalControlState::MCM_CONTROL,
      true,
      error_message);

    REQUIRE_FALSE(result.success);
    REQUIRE_FALSE(error_message.empty());
  }

  interface_adapter->joinReceptionThread();
  interface_adapter->closeSocket();
}

TEST_CASE("SygnalInterfaceSocketcan arbitrary MCM IDs", "[in_memory]")
{
  auto interface_adapter = std::make_shared<polymath::socketcan::InMemoryCanTransport>();
  SimulatedBus bus(*interface_adapter);

  REQUIRE(interface_adapter->openSocket());

  // Non-default, non-contiguous bus addresses with only some subsystems configured.
  // The heartbeat's subsystem_id field is 1 bit, so subsystems are limited to 0 and 1.
  constexpr uint8_t kCustomBusId = 3;
  constexpr uint8_t kSecondCustomBusId = 7;
  const std::vector<polymath::sygnal::McmId> kCustomMcmIds{
    {kCustomBusId, 1},
    {kSecondCustomBusId, 0},
  };
  auto sygnal_interface =
    std::make_unique<polymath::sygnal::SygnalInterfaceSocketcan>(interface_adapter, kCustomMcmIds);

  std::promise<void> frame_received_promise;
  std::future<void> frame_received_future = frame_received_promise.get_future();

  REQUIRE(interface_adapter->setOnReceiveCallback(
    [&sygnal_interface, &frame_received_promise](std::unique_ptr<const polymath::socketcan::CanFrame> frame) {
      sygnal_interface->parse(*frame);
      frame_received_promise.set_value();
    }));

  REQUIRE(interface_adapter->startReceptionThread());

  SECTION("Heartbeat for a configured subsystem on a custom bus is parsed")
  {
    constexpr uint8_t subsystem_id = 1;
    constexpr uint8_t system_state = static_cast<uint8_t>(polymath::sygnal::SygnalSystemState::MCM_CONTROL);
    std::array<uint8_t, 5> interface_states = {1, 1, 1, 1, 1};

    REQUIRE(bus.reply(createHeartbeatFrame(kCustomBusId, subsystem_id, system_state, interface_states)));
    REQUIRE(frame_received_future.wait_for(std::chrono::seconds(2)) == std::future_status::ready);

    auto mcm_state_opt = sygnal_interface->get_sygnal_mcm_state(kCustomBusId, subsystem_id);
    REQUIRE(mcm_state_opt.has_value());
    REQUIRE(mcm_state_opt.value() == polymath::sygnal::SygnalSystemState::MCM_CONTROL);

    // The other configured entry has not sent a heartbeat, so it keeps its initial state
    REQUIRE(sygnal_interface->get_sygnal_mcm_state(kSecondCustomBusId, 0).value() != mcm_state_opt.value());
    // Unconfigured subsystem on a configured bus and unconfigured bus return nullopt
    REQUIRE_FALSE(sygnal_interface->get_sygnal_mcm_state(kCustomBusId, 0).has_value());
    REQUIRE_FALSE(sygnal_interface->get_sygnal_mcm_state(polymath::sygnal::SECONDARY_MCM_BUS_ADDRESS, 0).has_value());
  }

  SECTION("Heartbeat for a configured subsystem on a second custom bus is parsed")
  {
    constexpr uint8_t subsystem_id = 0;
    constexpr uint8_t system_state = static_cast<uint8_t>(polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    std::array<uint8_t, 5> interface_states = {0, 0, 0, 0, 0};

    REQUIRE(bus.reply(createHeartbeatFrame(kSecondCustomBusId, subsystem_id, system_state, interface_states)));
    REQUIRE(frame_received_future.wait_for(std::chrono::seconds(2)) == std::future_status::ready);

    auto mcm_state_opt = sygnal_interface->get_sygnal_mcm_state(kSecondCustomBusId, subsystem_id);
    REQUIRE(mcm_state_opt.has_value());
    REQUIRE(mcm_state_opt.value() == polymath::sygnal::SygnalSystemState::HUMAN_CONTROL);
    REQUIRE_FALSE(sygnal_interface->get_sygnal_mcm_state(kSecondCustomBusId, 1).has_value());
  }

  interface_adapter->joinReceptionThread();
  interface_adapter->closeSocket();
}
