#include "edu_robot/hardware/ethernet_gateway/hardware_component_factory.hpp"
#include "edu_robot/hardware/ethernet_gateway/imu_sensor_hardware.hpp"
#include "edu_robot/hardware/ethernet_gateway/lighting_hardware.hpp"
#include "edu_robot/hardware/ethernet_gateway/motor_controller_hardware.hpp"
#include "edu_robot/hardware/ethernet_gateway/range_sensor_hardware.hpp"
#include "edu_robot/hardware/ethernet_gateway/ethernet_gateway_shield.hpp"
#include "edu_robot/hardware/can_gateway/lighting_hardware.hpp"
#include "edu_robot/hardware/can_gateway/sensor_log_adapter.hpp"
#include "edu_robot/hardware/can_gateway/sensor_tof_sensor_ring_adapter.hpp"
#include "edu_robot/hardware/can_gateway/sensor_virtual_range_adapter.hpp"

#include <sensorring/SensorRingFactory.hpp>
#include <sensorring/logger/Logger.hpp>
#include <sensorring/manager/ManagerParams.hpp>
#include <sensorring/manager/MeasurementManager.hpp>
#include <sensorring/math/Math.hpp>
#include <sensorring/interface/InterfaceParams.hpp>
#include <edu_robot/sensor.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

#include <stdexcept>
#include <unordered_map>
#include <vector>

#include <memory>
#include <rclcpp/node.hpp>

namespace eduart {
namespace robot {
namespace hardware {
namespace ethernet {

HardwareComponentFactory& HardwareComponentFactory::addLighting(const std::string& lighting_name)
{
  _hardware[lighting_name] = std::make_unique<ethernet::LightingHardware>(
    lighting_name, _shield->getExecuter(), _shield->getCommunicator()
  );

  return *this;
} 

HardwareComponentFactory& HardwareComponentFactory::addSensorRing(
  const std::string& sensor_name, const std::vector<std::string>& left_sensor_names,
  const std::vector<std::string>& right_sensor_names, rclcpp::Node& ros_node)
{
  can_gateway::SensorLogAdapter::getInstance()->initialize(ros_node);
  sensorring::SensorRingFactory factory(sensorring::ValidationMode::Relaxed);

  sensorring::device::HTPA32_Params thermal_params;
  thermal_params.enable = false;
  factory.setDefaultDeviceParams(thermal_params);

  std::vector<tf2::Transform> all_transforms;
  const std::string left_prefix = sensor_name + "_left";
  const std::string right_prefix = sensor_name + "_right";

  // The sensor-ring Ethernet interface tunnels the two CAN buses through the gateway.
  ros_node.declare_parameter<std::string>("sensorring.ethernet.host", "192.168.2.20");
  ros_node.declare_parameter<int>("sensorring.ethernet.port", 1234);
  const auto host = ros_node.get_parameter("sensorring.ethernet.host").as_string();
  const auto port = static_cast<unsigned short>(ros_node.get_parameter("sensorring.ethernet.port").as_int());

  const auto add_ring_boards = [&](unsigned char bus_index, const std::string& prefix,
                                   const std::vector<std::string>& board_names,
                                   sensorring::board::Orientation orientation) {
    factory.addInterface(sensorring::com::Ethernet2CanParams(host, port, bus_index));
    for (const auto& board_name : board_names) {
      const tf2::Transform tf = Sensor::get_transform_from_parameter(prefix + '.' + board_name, ros_node);
      all_transforms.push_back(tf);

      tf2::Matrix3x3 rotation(tf.getRotation());
      double roll, pitch, yaw;
      rotation.getRPY(roll, pitch, yaw);

      sensorring::board::SensorBoardParams board;
      board.orientation = orientation;
      board.translation = {tf.getOrigin().x(), tf.getOrigin().y(), tf.getOrigin().z()};
      board.rotation = {sensorring::math::radiansToDegrees(roll),
                        sensorring::math::radiansToDegrees(pitch),
                        sensorring::math::radiansToDegrees(yaw)};
      if (board_name == "front") {
        board.board_type = sensorring::board::SensorBoardType::Headlight;
      } else if (board_name == "rear") {
        board.board_type = sensorring::board::SensorBoardType::Taillight;
      }
      factory.expectBoard(board);
    }
  };

  add_ring_boards(0, left_prefix, left_sensor_names, sensorring::board::Orientation::Left);
  add_ring_boards(1, right_prefix, right_sensor_names, sensorring::board::Orientation::Right);

  sensorring::manager::ManagerParams params;
  _measurement_manager = std::make_shared<sensorring::manager::MeasurementManager>(params, factory);
  _hardware[sensor_name] = std::make_shared<can_gateway::SensorTofSensorRingAdapter>(_measurement_manager);

  _shield->getExecuter()->addJob(
    [manager = _measurement_manager] { manager->measureSome(); },
    std::chrono::microseconds(1000));

  std::vector<std::string> all_names = left_sensor_names;
  all_names.insert(all_names.end(), right_sensor_names.begin(), right_sensor_names.end());
  std::vector<std::string> all_prefixes;
  for (const auto& name : left_sensor_names) all_prefixes.push_back(left_prefix + '.' + name);
  for (const auto& name : right_sensor_names) all_prefixes.push_back(right_prefix + '.' + name);

  for (std::size_t i = 0; i < all_prefixes.size(); ++i) {
    const std::string parameter_name = all_prefixes[i] + ".virtual_range_sensor";
    ros_node.declare_parameter<bool>(parameter_name, false);
    if (ros_node.get_parameter(parameter_name).as_bool()) {
      const std::string side = (i < left_sensor_names.size()) ? "left" : "right";
      const std::string range_name = "range/" + all_names[i] + "/" + side;
      _hardware[range_name] = std::make_shared<can_gateway::SensorVirtualRangeAdapter>(
        _measurement_manager, static_cast<unsigned int>(i), all_transforms[i]);
    }
  }
  return *this;
}

HardwareComponentFactory& HardwareComponentFactory::addLighting()
{
  if (!_measurement_manager) {
    throw std::logic_error("addSensorRing() must be called before addLighting()");
  }

  std::unordered_map<std::string, std::vector<std::size_t>> zones;
  zones["all"]; zones["head"]; zones["back"]; zones["left_side"]; zones["right_side"];
  const auto lights = _measurement_manager->lights();
  for (std::size_t i = 0; i < lights.size(); ++i) {
    zones["all"].push_back(i);
    const auto& light = lights[i];
    const std::string side =
      light.getBoardContext()->orientation == sensorring::board::Orientation::Left ? "left_side" : "right_side";
    zones[side].push_back(i);
    if (light.getBoardContext()->board_type == sensorring::board::SensorBoardType::Headlight) zones["head"].push_back(i);
    if (light.getBoardContext()->board_type == sensorring::board::SensorBoardType::Taillight) zones["back"].push_back(i);
  }

  auto manager = std::make_shared<can_gateway::LightingHardwareManager>(_measurement_manager, std::move(zones));
  for (const auto& name : {"all", "head", "back", "left_side", "right_side"}) {
    _hardware[name] = std::make_shared<can_gateway::LightingGroup>(name, manager);
  }
  return *this;
}

HardwareComponentFactory& HardwareComponentFactory::addMotorController(
  const std::string& controller_name, const MotorControllerHardware<2>::Parameter& parameter)
{
  auto compound_motor = std::make_shared<MotorControllerHardware<2>>(
    controller_name, parameter, _shield->getExecuter(), _shield->getCommunicator());
  _motor_controller_hardware.push_back(compound_motor);

  return *this;
}

HardwareComponentFactory& HardwareComponentFactory::addSingleChannelMotorController(
  const std::string& controller_name, const MotorControllerHardware<1>::Parameter& parameter)
{
  auto compound_motor = std::make_shared<MotorControllerHardware<1>>(
    controller_name, parameter, _shield->getExecuter(), _shield->getCommunicator());
  _motor_controller_hardware.push_back(compound_motor);

  return *this;
}

HardwareComponentFactory& HardwareComponentFactory::addRangeSensor(
  const std::string& sensor_name, const std::uint8_t id)
{
  auto range_sensor_hardware = std::make_shared<RangeSensorHardware>(
    id, _shield->getExecuter(), _shield->getCommunicator()
  );
  _hardware[sensor_name] = range_sensor_hardware;
  return *this;
}                                               
  
HardwareComponentFactory& HardwareComponentFactory::addImuSensor(
  const std::string& sensor_name)
{
  auto imu_hardware = std::make_shared<ImuSensorHardware>(
    _shield->getExecuter(), _shield->getCommunicator()
  );
  _hardware[sensor_name] = imu_hardware;
  return *this;
}

} // end namespace ethernet
} // end namespace hardware
} // end namespace eduart
} // end namespace robot
