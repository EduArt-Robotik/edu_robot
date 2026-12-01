## Build Nodes
### Eduard IotBot
add_executable(eduard-iot-bot
  eduard_iot_bot_node.cpp
)
target_link_libraries(eduard-iot-bot
  eduart-iotbot-shield
  eduart-bot
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "eduard-iot-bot")

### Eduard Ehternet Gateway
add_executable(eduard-ethernet-gateway-bot
  eduard_ethernet_gateway_bot_node.cpp
)
target_link_libraries(eduard-ethernet-gateway-bot
  eduart-ethernet-gateway
  eduart-bot
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "eduard-ethernet-gateway-bot")

### Eduard V3 Ethernet Gateway
add_executable(eduard-v3-ethernet-gateway-bot
  eduard_v3_ethernet_gateway_bot_node.cpp
)
target_link_libraries(eduard-v3-ethernet-gateway-bot
  eduart-ethernet-gateway
  eduart-bot
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "eduard-v3-ethernet-gateway-bot")

### Universal Ehternet Gateway Bot
add_executable(universal-ethernet-gateway-bot
  universal_ethernet_gateway_bot_node.cpp
)
target_link_libraries(universal-ethernet-gateway-bot
  eduart-ethernet-gateway
  eduart-bot
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "universal-ethernet-gateway-bot")

### Eduard 360 Pi Bot
add_executable(eduard-360-pi-bot
  eduard_360_pi_node.cpp
)
target_link_libraries(eduard-360-pi-bot
  eduart-bot
  eduart-hardware-can
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "eduard-360-pi-bot")

### Universal Bot 360
add_executable(universal-360-pi-bot
  universal_360_pi_bot_node.cpp
)
target_link_libraries(universal-360-pi-bot
  eduart-bot
  eduart-hardware-can
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "universal-360-pi-bot")

### Rebel Move Bot
add_executable(rebel-move-360-pi-bot
  rebel_move_360_pi_bot_node.cpp
)
target_link_libraries(rebel-move-360-pi-bot
  igus
  eduart-bot
  eduart-hardware-can
  rclcpp::rclcpp
)
set(BUILT_NODES ${BUILT_NODES} "rebel-move-360-pi-bot")

# Populating Built Nodes
set(BUILT_NODES ${BUILT_NODES} PARENT_SCOPE)