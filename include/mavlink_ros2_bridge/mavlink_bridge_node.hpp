#pragma once

#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <bme_common_msgs/msg/auto_log.hpp>
#include <bme_common_msgs/msg/gnss_solution.hpp>
#include <bme_common_msgs/msg/mav_modes.hpp>

#include <common/mavlink.h>
#include "mavlink_ros2_bridge/udp_socket.hpp"

class MAVLinkBridgeNode : public rclcpp::Node {
public:
    MAVLinkBridgeNode();

private:
    // --- Constants ---
    static constexpr uint16_t LOCAL_PORT = 14551;
    static constexpr uint16_t REMOTE_PORT = 14550;
    static constexpr uint32_t ARDUPILOT_GUIDED_ARMED = 217;
    static constexpr uint32_t ARDUPILOT_GUIDED_DISARMED = 89;

    // --- QGC parameter definition ---
    struct ParamEntry {
        std::string name;
        float default_value;
        std::string ros_name = "";
        // false: never written to / read from the persistence file, so the
        // value always starts at default_value (e.g. engine on/off).
        bool persistent = true;

        const std::string& rosName() const
        {
            return ros_name.empty() ? name : ros_name;
        }
    };
    static const std::vector<ParamEntry>& paramEntries();
    // Parameters exposed only when the enable_ajk_params ROS parameter is true.
    static const std::vector<ParamEntry>& ajkParamEntries();

    // Parameters exposed to QGC: paramEntries() followed by the optional
    // groups, so the indices of the common parameters never change.
    std::vector<ParamEntry> params_;
    bool enable_ajk_params_ = false;

    // --- UDP & MAVLink ---
    UDPSocket socket_;
    mavlink_system_t mavlink_system_;
    std::string gcs_ip_;

    // --- MAVLink state ---
    // Mode
    uint64_t base_mode_ = 0;
    uint64_t custom_mode_ = 0;
    bool mission_start_ = false;

    // Mission protocol
    bool is_mission_request_ = false;
    int mission_total_seq_ = 0;
    uint16_t mission_seq_ = 0;
    int prev_mission_seq_ = -1;

    // Parameter protocol
    bool param_set_pending_ = false;
    char pending_param_id_[17] = {};
    std::string pending_ros_param_name_;
    float pending_param_value_ = 0.0f;
    uint8_t pending_param_type_ = 0;

    // --- Sensor data (from ROS subscribers) ---
    int32_t gps_lat_ = static_cast<int32_t>(35.736805 * 1e7);
    int32_t gps_lon_ = static_cast<int32_t>(139.539676 * 1e7);
    int32_t gps_alt_ = 10000;
    uint8_t gps_fix_type_ = GPS_FIX_TYPE_RTK_FIXED;
    uint8_t gps_satellites_ = 0;

    double yaw_ = 0.0;
    uint16_t estimator_flags_ = 0;

    int current_seq_ = 0;
    float cross_track_error_ = 0.0f;
    float angular_z_ = 0.0f;

    // --- Parameter send queue (paced for high-latency links) ---
    std::vector<uint16_t> param_send_queue_;
    rclcpp::TimerBase::SharedPtr param_send_timer_;
    void onParamSendTimer();

    // --- Remote endpoint logging ---
    std::string last_remote_endpoint_;

    // --- Timers ---
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
    rclcpp::TimerBase::SharedPtr receive_timer_;
    rclcpp::TimerBase::SharedPtr mission_request_timer_;

    // --- Subscribers ---
    rclcpp::Subscription<bme_common_msgs::msg::GnssSolution>::SharedPtr gnss_sub_;
    rclcpp::Subscription<bme_common_msgs::msg::AutoLog>::SharedPtr auto_log_sub_;

    // --- Publishers ---
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr mission_pub_;
    rclcpp::Publisher<bme_common_msgs::msg::MavModes>::SharedPtr modes_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr joystick_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr mission_set_current_pub_;

    // --- Timer callbacks ---
    void onHeartbeatTimer();
    void onReceiveTimer();
    void onMissionRequestTimer();

    // --- Subscriber callbacks ---
    void onGnssReceived(const bme_common_msgs::msg::GnssSolution::SharedPtr msg);
    void onAutoLogReceived(const bme_common_msgs::msg::AutoLog::SharedPtr msg);

    // --- MAVLink message dispatch ---
    void handleMavlinkMessage(const mavlink_message_t& msg);

    // --- Individual MAVLink message handlers ---
    void handleHeartbeat();
    void handleSetMode(const mavlink_message_t& msg);
    void handleParamRequestList();
    void handleParamSet(const mavlink_message_t& msg);
    void handleMissionRequestList(const mavlink_message_t& msg);
    void handleMissionSetCurrent(const mavlink_message_t& msg);
    void handleMissionCount(const mavlink_message_t& msg);
    void handleManualControl(const mavlink_message_t& msg);
    void handleMissionItemInt(const mavlink_message_t& msg);
    void handleCommandLong(const mavlink_message_t& msg);

    // --- Parameter persistence ---
    std::string param_file_path_;
    std::map<std::string, double> loadParameters();
    void saveParameters();

    // --- Helpers ---
    void sendMavlinkMessage(mavlink_message_t& msg);
    void sendParamValue(const std::string& param_id, float value, uint8_t type,
                        uint16_t count, uint16_t index);
    std::string resolveParamName(const std::string& param_id) const;
    uint64_t microsSinceEpoch() const;
};
