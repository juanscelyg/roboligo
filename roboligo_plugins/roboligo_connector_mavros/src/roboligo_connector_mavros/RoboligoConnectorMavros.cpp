//  Copyright 2026 Juan S. Cely G.

//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      https://www.apache.org/licenses/LICENSE-2.0

//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#include <cmath>

#include "roboligo_connector_mavros/RoboligoConnectorMavros.hpp"

using namespace std::chrono_literals;

namespace roboligo
{
void
RoboligoConnectorMavros::on_initialize()
{
  auto node = get_node();
  const auto & plugin_name = get_plugin_name();
        // Parameters
  node->declare_parameter<bool>(plugin_name + ".verbose", verbose_);
  node->declare_parameter<double>(plugin_name + ".init_alt", init_alt_);

  node->get_parameter<bool>(plugin_name + ".verbose", verbose_);
  node->get_parameter<double>(plugin_name + ".init_alt", init_alt_);

  node->declare_parameter<bool>(plugin_name + ".use_gps", use_gps_);
  node->declare_parameter<double>(plugin_name + ".gp_origin.latitude", origin_latitude_);
  node->declare_parameter<double>(plugin_name + ".gp_origin.longitude", origin_longitude_);
  node->declare_parameter<double>(plugin_name + ".gp_origin.altitude", origin_altitude_);

  node->get_parameter<bool>(plugin_name + ".use_gps", use_gps_);
  node->get_parameter<double>(plugin_name + ".gp_origin.latitude", origin_latitude_);
  node->get_parameter<double>(plugin_name + ".gp_origin.longitude", origin_longitude_);
  node->get_parameter<double>(plugin_name + ".gp_origin.altitude", origin_altitude_);

        // Service

  arming_interface = std::make_shared<roboligo::Service>("arming",
            "/mavros/mavros/cmd/arming");

  disarming_interface = std::make_shared<roboligo::Service>("disarming",
            "/mavros/mavros/cmd/arming");

  takingoff_interface = std::make_shared<roboligo::Service>("takingoff",
            "/mavros/mavros/set_mode");

  landing_interface = std::make_shared<roboligo::Service>("landing",
            "/mavros/mavros/set_mode");

  offboarding_interface = std::make_shared<roboligo::Service>("offboarding",
            "/mavros/mavros/set_mode");

  standingby_interface = std::make_shared<roboligo::Service>("standingby",
            "/mavros/mavros/set_mode");

  params_interface = std::make_shared<roboligo::Service>("params",
            "/mavros/mavros/param/set");

        // Topics

  gp_origin_interface = std::make_shared<roboligo::Output>("gp_origin",
            "/mavros/mavros/global_position/set_gp_origin");

  gp_origin_status_interface = std::make_shared<roboligo::Input>("gp_origin_status",
            "/mavros/mavros/global_position/gp_origin");

  vision_pose_interface = std::make_shared<roboligo::Input>("vision_pose",
            "/mavros/mavros/vision_pose/pose");

        //services
  arming = node->create_client<mavros_msgs::srv::CommandBool>(
            arming_interface->get_topic());

  disarming = node->create_client<mavros_msgs::srv::CommandBool>(
            arming_interface->get_topic());

  takingoff = node->create_client<mavros_msgs::srv::SetMode>(
            takingoff_interface->get_topic());

  landing = node->create_client<mavros_msgs::srv::SetMode>(
            landing_interface->get_topic());

  offboarding = node->create_client<mavros_msgs::srv::SetMode>(
            offboarding_interface->get_topic());

  standingby = node->create_client<mavros_msgs::srv::SetMode>(
            standingby_interface->get_topic());

  params_change = node->create_client<mavros_msgs::srv::ParamSetV2>(
            params_interface->get_topic());

        // Global origin (no GPS): sent once external vision reaches the autopilot
  if (!use_gps_) {
    gp_origin_pub = node->create_publisher<geographic_msgs::msg::GeoPointStamped>(
              gp_origin_interface->get_topic(), 10);

    vision_pose_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
              vision_pose_interface->get_topic(), rclcpp::QoS(10).best_effort(),
              [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr) {
                vision_pose_interface->set_available(true);
                if (!vision_received_) {
                  vision_received_ = true;
                  RCLCPP_INFO_STREAM(get_node()->get_logger(),
                      "External vision received on " << vision_pose_interface->get_topic());
                }
              });

    gp_origin_sub = node->create_subscription<geographic_msgs::msg::GeoPointStamped>(
              gp_origin_status_interface->get_topic(), rclcpp::QoS(10).best_effort(),
              [this](geographic_msgs::msg::GeoPointStamped::ConstSharedPtr msg) {
                gp_origin_status_interface->set_available(true);
                if (origin_set_ || origin_attempts_ == 0) {
                  return;
                }
                if (std::abs(msg->position.latitude - origin_latitude_) < 1e-6 &&
                std::abs(msg->position.longitude - origin_longitude_) < 1e-6 &&
                std::abs(msg->position.altitude - origin_altitude_) < 1.0)
                {
                  origin_set_ = true;
                  RCLCPP_INFO(get_node()->get_logger(),
                      "Global origin set (lat %.7f, lon %.7f, alt %.3f m)",
                      msg->position.latitude, msg->position.longitude, msg->position.altitude);
                }
              });
  }

}

void
RoboligoConnectorMavros::on_set(RobotState & robot_state)
{
  auto node = get_node();
  RCLCPP_INFO(node->get_logger(), "Mavros Connector --> Starting On set");

  takingoff_value = robot_state.get_trigger("takeoff")->get_value();
  landing_value = robot_state.get_trigger("landing")->get_value();
  offboarding_value = robot_state.get_trigger("offboard")->get_value();
  standingby_value = robot_state.get_trigger("standby")->get_value();
  RCLCPP_INFO(node->get_logger(), "Mavros Connector takeoff set--> %s", takingoff_value.c_str());
  RCLCPP_INFO(node->get_logger(), "Mavros Connector landing set --> %s", landing_value.c_str());
  RCLCPP_INFO(node->get_logger(), "Mavros Connector offboard set --> %s",
      offboarding_value.c_str());
  RCLCPP_INFO(node->get_logger(), "Mavros Connector StandBy set --> %s", standingby_value.c_str());

  std::function<void()> arming_callback = std::bind(&RoboligoConnectorMavros::arming_callback,
      this);
  robot_state.get_trigger("arming")->register_callback(arming_callback);

  std::function<void()> disarming_callback = std::bind(&RoboligoConnectorMavros::disarming_callback,
      this);
  robot_state.get_trigger("disarming")->register_callback(disarming_callback);

  std::function<void()> takingoff_callback = std::bind(&RoboligoConnectorMavros::takingoff_callback,
      this);
  robot_state.get_trigger("takeoff")->register_callback(takingoff_callback);

  std::function<void()> landing_callback = std::bind(&RoboligoConnectorMavros::landing_callback,
      this);
  robot_state.get_trigger("landing")->register_callback(landing_callback);

  std::function<void()> offboarding_callback =
    std::bind(&RoboligoConnectorMavros::offboarding_callback, this);
  robot_state.get_trigger("offboard")->register_callback(offboarding_callback);

  std::function<void()> standingby_callback =
    std::bind(&RoboligoConnectorMavros::standingby_callback, this);
  robot_state.get_trigger("standby")->register_callback(standingby_callback);

  robot_state.imu->init("imu", "/mavros/mavros/imu/data");
  robot_state.gps->init("gps", "/mavros/mavros/global_position/global");
  robot_state.battery->init("baterry", "/mavros/mavros/battery");
  robot_state.odom->init("odom", "/mavros/mavros/local_position/odom");
  robot_state.position_target->init("output_position_target", "/mavros/mavros/setpoint_raw/local");
  robot_state.input->init("input", "/cmd_vel");
  robot_state.input->set_stamp(robot_state.is_stamped());

  set_data_loss_exception(7);
  set_rcl_loss_exception(2);
  set_data_loss_action(0);
  set_time_disarm_preflight(60.0);
  set_data_loss_offboard_time(30.0);
  set_init_altitude(init_alt_);
  if (!use_gps_) {
    set_no_gps_params();
  }

  RCLCPP_INFO(node->get_logger(), "Mavros Connector --> Finishing On set");
}

void
RoboligoConnectorMavros::on_update(RobotState & robot_state)
{
  auto node = get_node();
  if (!use_gps_ && vision_received_ && !origin_set_) {
    send_gp_origin();
  }
        // RCLCPP_INFO_STREAM(node->get_logger(), "Available: " << robot_state.is_available() <<
        //                                         "Available input: " << robot_state.input->is_available() <<
        //                                         "Position targe configured: " << robot_state.position_target->is_configured());
  if(robot_state.is_available() && robot_state.input->is_available() &&
    robot_state.position_target->is_configured())
  {
    auto msg = mavros_msgs::msg::PositionTarget();
    msg.coordinate_frame = robot_state.position_target->position_target.coordinate_frame;
    msg.type_mask = robot_state.position_target->position_target.type_mask;

    geometry_msgs::msg::Vector3 velocity;
    float yaw_rate;

    if(robot_state.input->is_stamped()) {
      msg.header.stamp = robot_state.input->twist_stamped.data->header.stamp;

      velocity.x = robot_state.input->twist_stamped.data->twist.linear.x;
      velocity.y = robot_state.input->twist_stamped.data->twist.linear.y;
      velocity.z = robot_state.input->twist_stamped.data->twist.linear.z;

      yaw_rate = robot_state.input->twist_stamped.data->twist.angular.z;


    } else {
      msg.header.stamp = node->get_clock()->now();

      velocity.x = robot_state.input->twist.data->linear.x;
      velocity.y = robot_state.input->twist.data->linear.y;
      velocity.z = robot_state.input->twist.data->linear.z;

      yaw_rate = robot_state.input->twist.data->angular.z;

    }
    msg.velocity = velocity;
    msg.yaw_rate = yaw_rate;
    robot_state.position_target->position_target.publisher->publish(msg);

  }
}

void
RoboligoConnectorMavros::arming_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Arming was required");
  auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
  request->value = true;
  while (!arming->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << arming_interface->get_topic() << " not available, waiting again...");
  }
  auto result = arming->async_send_request(request);
}

void
RoboligoConnectorMavros::disarming_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Disarming was required");
  auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
  request->value = false;
  while (!disarming->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << disarming_interface->get_topic() << " not available, waiting again...");
  }
  auto result = disarming->async_send_request(request);
}

void
RoboligoConnectorMavros::takingoff_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Taking off was required");
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = takingoff_value;
  while (!takingoff->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << takingoff_interface->get_topic() << " not available, waiting again...");
  }
  auto result = takingoff->async_send_request(request);
}

void
RoboligoConnectorMavros::landing_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Landing was required");
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = landing_value;

  while (!landing->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << landing_interface->get_topic() << " not available, waiting again...");
  }
  auto result = landing->async_send_request(request);
}

void
RoboligoConnectorMavros::offboarding_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Offboard mode was required");
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = offboarding_value;

  while (!offboarding->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << offboarding_interface->get_topic() << " not available, waiting again...");
  }
  auto result = offboarding->async_send_request(request);
}

void
RoboligoConnectorMavros::standingby_callback()
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "StandBy mode was required");
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = standingby_value;

  while (!standingby->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << standingby_interface->get_topic() << " not available, waiting again...");
  }
  auto result = standingby->async_send_request(request);
}

void
RoboligoConnectorMavros::set_data_loss_exception(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "DLL Exception will be change.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "COM_DLL_EXCEPT";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_data_loss_offboard_time(double time)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "DLL Time in Offboard mode will be change.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "COM_OF_LOSS_T";
  request->value.type = 3;
  request->value.double_value = time;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);

}

void
RoboligoConnectorMavros::set_data_loss_action(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "DLL Action will be change.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "NAV_DLL_ACT";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_time_disarm_preflight(double time)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Time DISARM in preflight will be change.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "COM_DISARM_PRFLT";
  request->value.type = 3;
  request->value.double_value = time;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_rcl_loss_exception(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "RCL except will be change.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "COM_RCL_EXCEPT";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_init_altitude(double init_altitude)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "Init altitude for takeoff will be changed.");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "MIS_TAKEOFF_ALT";
  request->value.type = 3;
  request->value.double_value = init_altitude;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_has_gps(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "SYS_HAS_GPS will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "SYS_HAS_GPS";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_gps_ctrl(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_GPS_CTRL will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_GPS_CTRL";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_arm_without_gps(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "COM_ARM_WO_GPS will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "COM_ARM_WO_GPS";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_ev_ctrl(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_EV_CTRL will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_EV_CTRL";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_height_ref(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_HGT_REF will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_HGT_REF";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_mag_type(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_MAG_TYPE will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_MAG_TYPE";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_ev_delay(double value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_EV_DELAY will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_EV_DELAY";
  request->value.type = 3;
  request->value.double_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_ekf2_ev_noise_mode(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "EKF2_EV_NOISE_MD will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "EKF2_EV_NOISE_MD";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_sim_gps_used(int value)
{
  auto node = get_node();
  RCLCPP_INFO_STREAM(node->get_logger(), "SIM_GPS_USED will be changed to " << value << ".");
  auto request = std::make_shared<mavros_msgs::srv::ParamSetV2_Request>();

  request->force_set = true;
  request->param_id = "SIM_GPS_USED";
  request->value.type = 2;
  request->value.integer_value = value;

  while (!params_change->wait_for_service(2s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
          "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO_STREAM(node->get_logger(),
        "service " << params_interface->get_topic() << " not available, waiting again...");
  }
  auto result = params_change->async_send_request(request);
}

void
RoboligoConnectorMavros::set_no_gps_params()
{
  auto node = get_node();
  RCLCPP_INFO(node->get_logger(), "Mavros Connector --> Configuring the autopilot without GPS");
  set_sim_gps_used(0);         // simulation only: the simulated GPS reports no fix
  set_has_gps(0);
  set_ekf2_gps_ctrl(0);
  set_arm_without_gps(1);
  set_ekf2_ev_ctrl(11);        // horizontal position + vertical position + yaw
  set_ekf2_height_ref(3);      // height reference: vision
  set_ekf2_mag_type(5);        // no magnetometer: yaw from vision
  set_ekf2_ev_delay(100.0);    // odometry latency (~0.1 s)
  set_ekf2_ev_noise_mode(1);   // PoseStamped carries no covariance: use EKF2_EVP/EVA_NOISE
}

void
RoboligoConnectorMavros::send_gp_origin()
{
  auto node = get_node();
  auto now = node->get_clock()->now();
  if (origin_attempts_ > 0 && (now - last_origin_time_).seconds() < 1.0) {
    return;
  }
  if (origin_attempts_ >= 10) {
    if (origin_attempts_ == 10) {
      RCLCPP_ERROR(node->get_logger(),
          "The autopilot did not report the global origin sent: check gp_origin.altitude");
      origin_attempts_++;
    }
    return;
  }

  geographic_msgs::msg::GeoPointStamped msg;
  msg.header.stamp = now;
  msg.position.latitude = origin_latitude_;
  msg.position.longitude = origin_longitude_;
  msg.position.altitude = origin_altitude_;
  gp_origin_pub->publish(msg);

  last_origin_time_ = now;
  origin_attempts_++;
  RCLCPP_INFO_STREAM(node->get_logger(),
      "Global origin sent to " << gp_origin_interface->get_topic() << " (" << origin_attempts_ << ")");
}

} // namespace roboligo

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(roboligo::RoboligoConnectorMavros, roboligo::ConnectorBase);
