/********************************************************************************
 * Copyright (c) 2025 Contributors to the Eclipse Foundation
 *
 * See the NOTICE file(s) distributed with this work for additional
 * information regarding copyright ownership.
 *
 * This program and the accompanying materials are made available under the
 * terms of the Eclipse Public License 2.0 which is available at
 * https://www.eclipse.org/legal/epl-2.0
 *
 * SPDX-License-Identifier: EPL-2.0
 ********************************************************************************/

#include "rosmaster_translator.hpp"
#include <dynamics/vehicle_command.hpp>

using namespace std::chrono_literals;

namespace adore
{
    RosmasterTranslator::RosmasterTranslator() : Node("rosmaster_translator")
    {
		rclcpp::QoS qos(1);
		qos.best_effort();
		
		load_parameters();

		tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    	tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

		main_timer = create_wall_timer(50ms, std::bind(&RosmasterTranslator::timer_callback, this));
		publisher_cmd_vel = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
		publisher_vehicle_state_dynamic = create_publisher<adore_ros2_msgs::msg::VehicleStateDynamic>("/ego_vehicle/vehicle_state_dynamic", 1);

		subscriber_vehicle_command = create_subscription<adore_ros2_msgs::msg::VehicleCommand>( "/ego_vehicle/next_vehicle_command", 1,
                                      		[this](const adore_ros2_msgs::msg::VehicleCommand& msg) { latest_vehicle_command = dynamics::conversions::to_cpp_type(msg); });
		subscriber_vel_raw = create_subscription<geometry_msgs::msg::Twist>("/vel_raw", qos, 
									[this](const geometry_msgs::msg::Twist& msg) { latest_vel_raw = msg; });
		subscriber_odom= create_subscription<nav_msgs::msg::Odometry>("/odom", qos, 
									[this](const nav_msgs::msg::Odometry& msg) { latest_odom = msg; });
	}

    /******************************* PUBLISHER RELATED FUNCTIONS ************************************************************/
	// ego_vehicle/trajectory_decision (SOLL: label = driving_mission, IF label = waiting for mission)

    void RosmasterTranslator::timer_callback()
    {	
		current_time     = now();
  		last_update_time = current_time;

    	if (this->latest_vehicle_command.has_value())
    	{
    		dynamics::VehicleCommand vehicle_command = this->latest_vehicle_command.value();

			geometry_msgs::msg::Twist message;
			message.linear.x = euler_integrate_acceleration(vehicle_command.acceleration);
			message.linear.y = 0.0;
			message.linear.z = 0.0;
			message.angular.x = 0.0;
			message.angular.y = 0.0;
			message.angular.z = calculate_yaw_rate(euler_integrate_acceleration(vehicle_command.acceleration), vehicle_command.steering_angle);

			RCLCPP_INFO(this->get_logger(), "Acceleration: '%f', Steering angle: '%f'", vehicle_command.acceleration, vehicle_command.steering_angle);
  			RCLCPP_INFO(this->get_logger(), "Velocity: '%f', Yaw rate: '%f'", message.linear.x, message.angular.z);
  			publisher_cmd_vel->publish(message);
		}
    	

		geometry_msgs::msg::Twist vel_raw;
		this->last_vel_raw = vel_raw;
		vel_raw = this->latest_vel_raw;

		nav_msgs::msg::Odometry odom;
		this->last_odom = odom;
		odom = this-> latest_odom;
		
		//get_tf_transform();
		if(!initial_position_set)
		{
			calculate_offset(odom.pose.pose.position.x, odom.pose.pose.position.y);
			//calculate_offset(x, y);
		}
		
		x = odom.pose.pose.position.x;
		y = odom.pose.pose.position.y;

		calculate_yaw(odom.pose.pose.orientation);

		adore_ros2_msgs::msg::VehicleStateDynamic state;
		state.x = x + offset_x;
		state.y = y + offset_y;
		state.z = 0.0;
		state.vx = vel_raw.linear.x;
		//state.vx = odom.twist.twist.linear.x;
		state.vy = 0.0;
		state.yaw_angle = yaw;
		//state.yaw_rate = deriviate_yaw_rate(yaw, last_vehicle_state_dynamic.yaw_rate);
		state.yaw_rate = vel_raw.angular.z;
		//state.yaw_rate = odom.twist.twist.angular.z;
		//state.steering_angle = euler_integrate_steering_rate(vel_raw.angular.z);
		//state.steering_angle = euler_integrate_steering_rate(odom.twist.twist.angular.z);
		state.steering_angle = deg_to_rad(vel_raw.linear.y);
		//state.steering_rate = vel_raw.angular.z;
		state.steering_rate = deriviate_steering_angle(deg_to_rad(vel_raw.linear.y),  deg_to_rad(last_vel_raw.linear.y));
		state.ax = deriviate_velocity(vel_raw.linear.x, last_vel_raw.linear.x);
		//state.ax = deriviate_velocity(odom.twist.twist.linear.x, last_odom.twist.twist.linear.x);
		state.ay = 0.0;
		state.time = current_time.seconds();
		state.header.stamp = current_time;
		state.header.frame_id = "world";
		last_vehicle_state_dynamic = state;

		//RCLCPP_INFO(this->get_logger(), "Rosmaster	X: %f, Y: %f, yaw: %f", x, y, yaw);
		RCLCPP_INFO(this->get_logger(), "ADORe		X: %f, Y: %f, yaw: %f", state.x, state.y, state.yaw_angle);
		publisher_vehicle_state_dynamic->publish(state);
    }

	void RosmasterTranslator::load_parameters()
	{
		start_position_x = declare_parameter<double>( "set_start_utm_position_x", 0.0 );
  		start_position_y = declare_parameter<double>( "set_start_utm_position_y", 0.0 );
		//start_position_yaw = declare_parameter<double>( "set_start_position_yaw", 0.0 );
	
		utm_zone = declare_parameter<int>( "set_start_utm_zone_number", 32 );
  		utm_letter = declare_parameter<std::string>( "set_start_utm_zone_letter", "U" );
	}

	void RosmasterTranslator::get_tf_transform() 
	{
		if (tf_buffer->canTransform(
        "map",
        "base_footprint",
        tf2::TimePointZero,
        tf2::durationFromSec(10.0))) {

			auto transform = tf_buffer->lookupTransform(
				"map",
				"base_footprint",
				tf2::TimePointZero
			);

			//calculate_offset(transform.transform.translation.x, transform.transform.translation.y);

			//x = transform.transform.translation.x;
			//y = transform.transform.translation.y;

			//calculate_yaw(transform.transform.rotation);
			calculate_yaw_offset(transform.transform.rotation);
		}
	}

	double RosmasterTranslator::deg_to_rad(const double& deg)
	{
		return deg * (std::numbers::pi / 180);
	}

	void RosmasterTranslator::calculate_offset(const double& x, const double& y) 
	{
		offset_x = start_position_x - x;
		offset_y = start_position_y - y;

		get_tf_transform();

		initial_position_set = true;
	}

	void RosmasterTranslator::calculate_yaw_offset(geometry_msgs::msg::Quaternion orientation)
	{
		tf2::Quaternion quaternion(orientation.x, orientation.y, orientation.z, orientation.w);	
		tf2::Matrix3x3(quaternion).getRPY(offset_roll, offset_pitch, offset_yaw);
	}

	void RosmasterTranslator::calculate_yaw(geometry_msgs::msg::Quaternion orientation) 
	{
		tf2::Quaternion quaternion(orientation.x, orientation.y, orientation.z, orientation.w);	
		tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

		RCLCPP_INFO(this->get_logger(), "Rosmaster	X: %f, Y: %f, yaw: %f, offset_yaw: %f", x, y, yaw, offset_yaw);

		//double temp = yaw;
		double temp = yaw + offset_yaw;
		temp +=  std::numbers::pi / 2.0;
		if (temp > std::numbers::pi)
		{
			temp -=  std::numbers::pi * 1.5;
		} 

		yaw = temp;
		
	}

	double RosmasterTranslator::calculate_yaw_rate(const double& velocity, const double& steering_angle)
	{
		return (velocity * std::tan(steering_angle)) / VEHICLE_WHEELBASE;
	}

    double RosmasterTranslator::euler_integrate_acceleration( const double& acceleration )
    {
      velocity += acceleration * VEHICLE_COMMAND_DELTA_TIME_SECONDS; 

      if (velocity < 0.0) {
        velocity = 0.0;
      }
      
      return velocity;
    }

	double RosmasterTranslator::deriviate_steering_angle(const double& steering_angle_latest, const double& steering_angle_last)
	{
		steering_rate = (steering_angle_latest - steering_angle_last) / VEHICLE_COMMAND_DELTA_TIME_SECONDS;

		return steering_rate;
	}

	double RosmasterTranslator::deriviate_velocity( const double& velocity_latest, const double& velocity_last) 
	{
		acceleration = (velocity_latest - velocity_last) / VEHICLE_COMMAND_DELTA_TIME_SECONDS;

		return acceleration;
	}

	double RosmasterTranslator::euler_integrate_steering_rate(const double& steering_rate) 
	{
		steering_angle += steering_rate * VEHICLE_COMMAND_DELTA_TIME_SECONDS;

		return steering_angle;
	}
}
