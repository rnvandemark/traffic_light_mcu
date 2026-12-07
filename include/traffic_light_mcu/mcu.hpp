#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <traffic_light_mcu_interfaces/srv/prepare_playback.hpp>
#include <traffic_light_playback_interfaces/msg/playback_event.hpp>

#include <cstdint>

namespace traffic_light_mcu {

class Mcu : public rclcpp::Node
{
protected:
    rclcpp::Service<traffic_light_mcu_interfaces::srv::PreparePlayback>::SharedPtr prepare_playback_ssv;
    rclcpp::Subscription<traffic_light_playback_interfaces::msg::PlaybackEvent>::SharedPtr playback_event_sub;

    bool current_plan_set;
    traffic_light_mcu_interfaces::msg::TrafficLightPlan current_plan;
    rclcpp::Time groud_truth_timestamp_clock;
    rclcpp::Duration groud_truth_timestamp_playback;
    int last_reached_state_red;
    int last_reached_state_ylw;
    int last_reached_state_grn;
    bool playback_paused;

    void prepare_playback_callback(
        const traffic_light_mcu_interfaces::srv::PreparePlayback::Request::SharedPtr req,
        traffic_light_mcu_interfaces::srv::PreparePlayback::Response::SharedPtr res
    );

    void playback_event_callback(const traffic_light_playback_interfaces::msg::PlaybackEvent& msg);

public:
    Mcu();
    ~Mcu();

    bool is_playback_paused() const;

    void evaluate(
        const rclcpp::Time& current_time,
        uint16& red_value,
        uint16& ylw_value,
        uint16& grn_value
    ) const;
};

}
