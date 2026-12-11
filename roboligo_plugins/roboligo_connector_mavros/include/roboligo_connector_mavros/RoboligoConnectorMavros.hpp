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

#ifndef ROBOLIGO_CONNECTOR_MAVROS__ROBOLIGOCONNECTORMAVROS_HPP_
#define ROBOLIGO_CONNECTOR_MAVROS__ROBOLIGOCONNECTORMAVROS_HPP_

#include <chrono>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"

#include "rcl_interfaces/msg/parameter.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"

#include "mavros_msgs/srv/param_set_v2.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geographic_msgs/msg/geo_point_stamped.hpp"

#include "roboligo_common/connector/ConnectorBase.hpp"

#include "roboligo_common/connector/commanders/Service.hpp"
#include "roboligo_common/connector/commanders/Input.hpp"
#include "roboligo_common/connector/commanders/Output.hpp"

#include "roboligo_common/types/RobotState.hpp"

namespace roboligo
{
    /**
    * @class RoboligoConnectorMavros
    * @brief Connector class that interfaces with MAVROS for drone control and management.
    *
    * This class extends ConnectorBase and provides functionality to manage drone operations
    * including arming, disarming, takeoff, landing, and offboarding through MAVROS services.
    * It handles communication with the autopilot via ROS 2 services and manages various
    * drone states and callbacks.
    */
class RoboligoConnectorMavros : public ConnectorBase
{
public:
            /**
            * @fn RoboligoConnectorMavros()
            * @brief Default constructor for RoboligoConnectorMavros.
            */
  RoboligoConnectorMavros() {}

            /**
            * @fn ~RoboligoConnectorMavros()
            * @brief Default destructor for RoboligoConnectorMavros.
            */
  ~RoboligoConnectorMavros() = default;

            /**
            * @fn void on_initialize() override
            * @brief Initializes the connector and sets up all service clients and interfaces.
            */
  void on_initialize() override;

            /**
            * @fn void on_set(RobotState & robot_state) override
            * @brief Sets the robot state and applies necessary configurations.
            * @param robot_state Reference to the robot state object to be set.
            */
  void on_set(RobotState & robot_state) override;

            /**
            * @fn void on_update(RobotState & robot_state) override
            * @brief Updates the robot state with current system information.
            * @param robot_state Reference to the robot state object to be updated.
            */
  void on_update(RobotState & robot_state) override;

            /**
            * @fn void on_exit(RobotState & robot_state)
            * @brief Handles cleanup when the connector exits.
            * @param robot_state Reference to the robot state object.
            */
  void on_exit([[maybe_unused]] RobotState & robot_state) {}

            /**
            * @fn void disarming_callback()
            * @brief Callback function triggered when disarming is requested.
            */
  void disarming_callback(void);

            /**
            * @fn void arming_callback()
            * @brief Callback function triggered when arming is requested.
            */
  void arming_callback(void);

            /**
            * @fn void takingoff_callback()
            * @brief Callback function triggered when takeoff is initiated.
            */
  void takingoff_callback(void);

            /**
            * @fn void landing_callback()
            * @brief Callback function triggered when landing is initiated.
            */
  void landing_callback(void);

            /**
            * @fn void offboarding_callback()
            * @brief Callback function triggered when offboarding is requested.
            */
  void offboarding_callback(void);

            /**
            * @fn void standingby_callback()
            * @brief Callback function triggered when standby mode is activated.
            */
  void standingby_callback(void);

            /**
            * @fn void set_data_loss_exception(int value)
            * @brief Sets the data loss exception behavior.
            * @param value Configuration value for data loss exception handling.
            */
  void set_data_loss_exception(int value);

            /**
            * @fn void set_data_loss_offboard_time(double time)
            * @brief Sets the time threshold for offboard action on data loss.
            * @param time Time in seconds before triggering offboard action.
            */
  void set_data_loss_offboard_time(double time);

            /**
            * @fn void set_data_loss_action(int value)
            * @brief Sets the action to perform when data loss is detected.
            * @param value Action type identifier.
            */
  void set_data_loss_action(int value);

            /**
            * @fn void set_time_disarm_preflight(double time)
            * @brief Sets the preflight disarm timeout.
            * @param time Time in seconds for preflight disarm.
            */
  void set_time_disarm_preflight(double time);

            /**
            * @fn void set_rcl_loss_exception(int value)
            * @brief Sets the RCL (RC Link) loss exception behavior.
            * @param value Configuration value for RCL loss exception handling.
            */
  void set_rcl_loss_exception(int value);

            /**
            * @fn void set_init_altitude(double init_altitude)
            * @brief Sets init value for altitude when it makes takeoff.
            * @param init_altitude Altitude value in meters to takeoff.
            */
  void set_init_altitude(double init_altitude);

            /**
            * @fn void set_has_gps(int value)
            * @brief Sets whether the system has a GPS receiver. (SYS_HAS_GPS)
            * @param value 1: GPS present, 0: no GPS (no GPS checks).
            */
  void set_has_gps(int value);

            /**
            * @fn void set_ekf2_gps_ctrl(int value)
            * @brief Sets which GPS measurements the EKF2 fuses. (EKF2_GPS_CTRL)
            * @param value Bitmask; 0 disables GPS fusion.
            */
  void set_ekf2_gps_ctrl(int value);

            /**
            * @fn void set_arm_without_gps(int value)
            * @brief Sets whether the vehicle can be armed without a GPS position. (COM_ARM_WO_GPS)
            * @param value 1: arming allowed without GPS.
            */
  void set_arm_without_gps(int value);

            /**
            * @fn void set_ekf2_ev_ctrl(int value)
            * @brief Sets which external vision measurements the EKF2 fuses. (EKF2_EV_CTRL)
            * @param value Bitmask; 11 = horizontal position + vertical position + yaw.
            */
  void set_ekf2_ev_ctrl(int value);

            /**
            * @fn void set_ekf2_height_ref(int value)
            * @brief Sets the height reference of the EKF2. (EKF2_HGT_REF)
            * @param value 0: barometer, 1: GPS, 2: range sensor, 3: vision.
            */
  void set_ekf2_height_ref(int value);

            /**
            * @fn void set_ekf2_mag_type(int value)
            * @brief Sets how the EKF2 uses the magnetometer. (EKF2_MAG_TYPE)
            * @param value 5: no magnetometer (yaw from external vision).
            */
  void set_ekf2_mag_type(int value);

            /**
            * @fn void set_ekf2_ev_delay(double value)
            * @brief Sets the external vision delay relative to the IMU. (EKF2_EV_DELAY)
            * @param value Delay in milliseconds.
            */
  void set_ekf2_ev_delay(double value);

            /**
            * @fn void set_ekf2_ev_noise_mode(int value)
            * @brief Sets where the external vision noise comes from. (EKF2_EV_NOISE_MD)
            * @param value 0: message covariance, 1: EKF2_EVP_NOISE/EKF2_EVA_NOISE parameters.
            */
  void set_ekf2_ev_noise_mode(int value);

            /**
            * @fn void set_sim_gps_used(int value)
            * @brief Sets the satellites reported by the simulated GPS (Gazebo bridge, simulation only). (SIM_GPS_USED)
            * @param value Below 4 the simulated GPS reports no fix.
            */
  void set_sim_gps_used(int value);

            /**
            * @fn void set_no_gps_params()
            * @brief Configures the autopilot to fly without GPS, aided by external vision only.
            */
  void set_no_gps_params(void);

            /**
            * @fn void send_gp_origin()
            * @brief Sends the global origin of the EKF2 (SET_GPS_GLOBAL_ORIGIN through MAVROS).
            *
            * Without GPS the EKF2 has no global origin, so PX4 neither sets home nor allows the
            * takeoff. It is sent once external vision is received, and again every second until
            * the autopilot reports it (gp_origin): every new origin resets the EKF2 frame.
            */
  void send_gp_origin(void);

            /**
            * @var disarming_interface
            * @brief Roboligo service interface for disarming operations.
            */
  std::shared_ptr<roboligo::Service> disarming_interface;

            /**
            * @var arming_interface
            * @brief Roboligo service interface for arming operations.
            */
  std::shared_ptr<roboligo::Service> arming_interface;

            /**
            * @var takingoff_interface
            * @brief Roboligo service interface for takeoff operations.
            */
  std::shared_ptr<roboligo::Service> takingoff_interface;

            /**
            * @var landing_interface
            * @brief Roboligo service interface for landing operations.
            */
  std::shared_ptr<roboligo::Service> landing_interface;

            /**
            * @var params_interface
            * @brief Roboligo service interface for parameter management.
            */
  std::shared_ptr<roboligo::Service> params_interface;

            /**
            * @var offboarding_interface
            * @brief Roboligo service interface for offboarding operations.
            */
  std::shared_ptr<roboligo::Service> offboarding_interface;

            /**
            * @var standingby_interface
            * @brief Roboligo service interface for standby mode operations.
            */
  std::shared_ptr<roboligo::Service> standingby_interface;

            /**
            * @var gp_origin_interface
            * @brief Roboligo output (topic) for setting the global origin of the EKF2.
            */
  std::shared_ptr<roboligo::Output> gp_origin_interface;

            /**
            * @var gp_origin_status_interface
            * @brief Roboligo input (topic) with the global origin reported by the autopilot.
            */
  std::shared_ptr<roboligo::Input> gp_origin_status_interface;

            /**
            * @var vision_pose_interface
            * @brief Roboligo input (topic) with the external vision pose sent to the autopilot.
            */
  std::shared_ptr<roboligo::Input> vision_pose_interface;

  rclcpp::Client<mavros_msgs::srv::ParamSetV2>::SharedPtr params_change;           ///< ROS 2 service client for changing MAVROS parameters

  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming;           ///< ROS 2 service client for arming the drone

  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr disarming;           ///< ROS 2 service client for disarming the drone

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr takingoff;           ///< ROS 2 service client for setting takeoff flight mode

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr landing;           ///< ROS 2 service client for setting landing flight mode

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr offboarding;           ///< ROS 2 service client for setting offboard flight mode

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr standingby;           ///< ROS 2 service client for setting standby flight mode

  rclcpp::Publisher<geographic_msgs::msg::GeoPointStamped>::SharedPtr gp_origin_pub;           ///< ROS 2 publisher of the global origin (MAVROS set_gp_origin)

  rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr gp_origin_sub;           ///< ROS 2 subscription to the global origin reported by the autopilot

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr vision_pose_sub;           ///< ROS 2 subscription to the external vision pose sent to the autopilot

  std::string takingoff_value;           ///< String identifier for takeoff flight mode

  std::string landing_value;           ///< String identifier for landing flight mode

  std::string offboarding_value;           ///< String identifier for offboard flight mode

  std::string standingby_value;           ///< String identifier for standby flight mode

protected:
  bool verbose_{false};             ///< Flag to enable verbose logging output. Default is false
  double init_alt_{0.5};            ///< Inital altitude for takeoff. Default value is 0.5 meters.
  bool use_gps_{true};              ///< False: the autopilot flies without GPS, aided by external vision. Default is true.
  double origin_latitude_{47.397742};   ///< Latitude of the global origin [deg] (no GPS).
  double origin_longitude_{8.545594};   ///< Longitude of the global origin [deg] (no GPS).
  double origin_altitude_{47.221};      ///< Altitude of the global origin [m, WGS84 ellipsoid] (no GPS).
  bool vision_received_{false};     ///< True once an external vision pose has been received.
  bool origin_set_{false};          ///< True once the autopilot reports the global origin sent.
  int origin_attempts_{0};          ///< Number of times the global origin has been sent.
  rclcpp::Time last_origin_time_;   ///< Time the global origin was last sent.

};
} // namespace roboligo
#endif // ROBOLIGO_CONNECTOR_MAVROS__ROBOLIGOCONNECTORMAVROS_HPP_
