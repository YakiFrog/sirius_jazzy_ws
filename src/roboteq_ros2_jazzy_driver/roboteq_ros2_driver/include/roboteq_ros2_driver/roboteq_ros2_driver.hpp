#ifndef ROBOTEQ_ROS2_DRIVER__ROBOTEQ_ROS2_DRIVER_HPP_
#define ROBOTEQ_ROS2_DRIVER__ROBOTEQ_ROS2_DRIVER_HPP_

#include "roboteq_ros2_driver/right_wheel_start_assist.hpp"
#include <math.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/header.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "roboteq_ros2_driver/msg/roboteq_status.hpp"
#include "roboteq_ros2_driver/msg/roboteq_diagnostics.hpp"


#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <thread>
#include <mutex>

namespace Roboteq
{
class Roboteq : public rclcpp::Node
{
  public:
  explicit Roboteq(); //(nodeOptions options?)
  ~Roboteq();

  private:
  // class atributes
  //rclcpp::Node::SharedPtr nh{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> odom_baselink_transform_;
  std::thread odom_thread_;
  std::mutex odom_mutex_;
  std::mutex telemetry_mutex_;

  // Roboteq telemetry (populated from the serial stream)
  bool telemetry_valid_{false};
  double tel_voltage_{0.0};
  double tel_voltage_internal_{0.0};
  double tel_voltage_5v_{0.0};
  double tel_current_ch1_{0.0};
  double tel_current_ch1_stamp_{-1.0};
  double tel_current_ch2_{0.0};
  double tel_battery_current_ch1_{0.0};
  double tel_battery_current_ch2_{0.0};
  double tel_rpm_ch1_{0.0};
  double tel_rpm_ch2_{0.0};
  double tel_temperature_{0.0};
  int tel_fault_flags_{0};
  bool publish_diagnostics_{true};
  double diagnostics_publish_hz_{50.0};
  int tel_status_flags_{0};
  int tel_motor_flags_[2]{0, 0};
  double tel_md_output_[2]{0.0, 0.0};
  bool tel_status_flags_received_{false};
  bool tel_motor_flags_received_[2]{false, false};
  bool tel_md_output_received_[2]{false, false};
  double tel_status_flags_stamp_{0.0};
  double tel_motor_flags_stamp_[2]{0.0, 0.0};
  double tel_md_output_stamp_[2]{0.0, 0.0};
  std::mutex command_mutex_;
  int sent_command_[2]{0, 0};
  bool command_write_ok_[2]{false, false};
  double sent_command_stamp_[2]{0.0, 0.0};
  roboteq_ros2_driver::msg::RoboteqDiagnostics control_diagnostics_;
  roboteq_ros2_driver::msg::RoboteqDiagnostics stop_diagnostics_;
  uint32_t latched_stop_reason_mask_{0};
  rclcpp::Publisher<roboteq_ros2_driver::msg::RoboteqDiagnostics>::SharedPtr diagnostics_pub_;

  // --- ソフトウェア閉ループ車輪速度制御 ---
  // エンコーダから推定した実車輪速度をフィードバックし、同定したFF(duty)に
  // PI補正を足して !G を送る。Roboteq内蔵閉ループはゲイン分解能が粗く発振するため、
  // ROS側で閉ループを構成する。
  bool closed_loop{};
  double right_wheel_start_duty{};
  RightWheelStartAssist right_wheel_start_assist_;
  double cl_kp{};
  double cl_ki{};
  double cl_kd{};
  double cl_control_hz{};
  int cl_max_duty{};
  double cl_anti_windup{};
  double cl_min_speed{};       // 閉ループの最低目標車輪速度[m/s] デッドバンド補償
  double cl_duty_slew{};       // duty変化の上限 [duty/s] 回生スパイク抑制
  double cl_duty_lpf_tau{};    // duty出力ローパス時定数[s] 速度振動抑制
  double cl_feedback_alpha{};  // 車輪速度フィードバックの平滑化係数(小さいほど強い)
  double last_duty_r_{0.0};
  double last_duty_l_{0.0};
  double filtered_duty_r_{0.0};
  double filtered_duty_l_{0.0};
  double target_right_speed_{0.0};
  double target_left_speed_{0.0};
  double actual_right_speed_{0.0};
  double actual_left_speed_{0.0};
  double cl_integral_r_{0.0};
  double cl_integral_l_{0.0};
  std::mutex speed_mutex_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // --- 非常停止(e-stop) ---
  // ソフトe-stop(/stop) と Roboteq が報告するフォルト(FF: 低電圧/短絡/E-stop)を
  // 統合し、閉ループ制御を安全に停止・リセットする。
  bool controller_release_pending_ = false;  // Explicit OFF awaits healthy MD, not a software latch.
  bool software_estop_{false};   // /stop(true) 由来
  bool hardware_estop_{false};   // FF/電圧/テレメトリ途絶 由来
  bool estop_active_{false};     // 上記のOR。制御はこのフラグで停止する
  int estop_bad_count_{0};       // 検知デバウンス
  int estop_good_count_{0};
  bool estop_latch_hardware{true};
  bool estop_detect_fault{};
  int estop_ff_mask{};
  double estop_min_voltage{};
  double estop_recovery_voltage{};
  double estop_telemetry_timeout{};
  int estop_debounce_count{};
  // 低電圧時のソフト停止。いきなり!G 0にせず、目標車輪速度を
  // low_voltage_stop_decel で0までランプしてから停止する。
  bool low_voltage_stop_active_{false};
  bool low_voltage_estop_{false};
  bool resume_ramp_active_{false};
  double limited_target_right_{0.0};
  double limited_target_left_{0.0};
  double low_voltage_confirm_time{};
  double low_voltage_stop_decel{};
  double low_voltage_hard_voltage{};
  double estop_recovery_hold{};
  double estop_resume_accel{};
  rclcpp::Time last_telemetry_time_{0, 0, RCL_ROS_TIME};
  bool has_last_telemetry_time_{false};

  bool running_;

  rclcpp::Time last_encoder_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_update_time_{0, 0, RCL_ROS_TIME};
  bool has_last_encoder_time_{false};
  std::vector<float> velocity_history_v_;
  std::vector<float> velocity_history_w_;

  uint32_t starttime{};
  uint32_t hstimer{};
  uint32_t mstimer{};
  uint32_t lstimer{};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr param_update_timer;

  // buffer for reading encoder counts
  unsigned int odom_idx{};
  char odom_buf[24]{};

  // toss out initial encoder readings
  char odom_encoder_toss{};

  bool first_time{};

  int32_t odom_encoder_left{};
  int32_t odom_encoder_right{};

  float odom_roll_left{};
  float odom_roll_right{};
  int32_t odom_encoder_left_old{};
  int32_t odom_encoder_right_old{};

  float odom_x{};
  float odom_y{};
  float odom_yaw{};
  float odom_last_x{};
  float odom_last_y{};
  float odom_last_yaw{};

  float motor_param{};
  bool straight{};

  int pulse{};
  float right_rpm_command{};
  float left_rpm_command{};
  float linear_x{};
  float angular_z{};
  float max_speed{};

  uint32_t odom_last_time{};


  // settings
  bool pub_odom_tf{};
  std::string odom_frame{};
  std::string base_frame{};
  std::string cmdvel_topic{};
  std::string odom_topic{};
  std::string port{};
  int baud{};
  bool open_loop{};
  double wheel_circumference{};
  double track_width{};
  int encoder_ppr{};
  int encoder_cpr{};
  double max_amps{};
  int max_rpm{};
  // odom stream interval (milliseconds) configurable so users can tune
  // how frequently the Roboteq controller sends encoder data (default 50ms -> 20Hz)
  int odom_stream_interval_ms{};
  // last interval value sent to device — used to re-send stream command when
  // parameter changes at runtime
  int last_sent_odom_stream_ms{};
  // publish rate for /odom (Hz). This is the maximum publish frequency; the
  // actual rate will also depend on the controller stream.
  double odom_publish_hz{};
  // user-tunable scale correction applied to odometry distances — useful for
  // calibrating mismatch between encoder counts and physical distance.
  double odom_scale{};
  // speed scale factor to calibrate commanded speed to match actual robot speed
  double speed_scale{};
  float gear_ratio{};
  
  // ソフトウェアP制御用のゲイン
  double kp_soft{};
  double min_speed_threshold{};
  double motor_sign_r{};
  double motor_sign_l{};
  double encoder_sign_r{};
  double encoder_sign_l{};
  double max_encoder_step_revolutions{};
  bool publish_status{};
  std::string status_topic{};
  double status_publish_hz{};

  // Test different odom msg memory
  //nav_msgs::msg::Odometry odom_msg{};
  nav_msgs::msg::Odometry odom_msg{};
  //geometry_msgs::msg::Twist twist_msg{};



    //
  // cmd_vel subscriber
  //
  void cmdvel_callback(const geometry_msgs::msg::Twist::SharedPtr twist_msg);
  void cmdvel_setup();
  void cmdvel_loop();
  void cmdvel_run();

  void bumper_callback(const std_msgs::msg::Bool::SharedPtr stop_msg);

  //
  // odom publisher
  //
  void odom_setup();
  void odom_stream(); 
  void odom_loop();
  void process_encoder_data(int32_t right_val, int32_t left_val);
  void process_telemetry(const std::string &line);
  void status_publish();
  void control_loop();
  double open_loop_duty(double wheel_speed_mps) const;
  // e-stop 状態の更新・閉ループ状態リセット・ハードウェアe-stop検知
  void update_estop_state();
  void reset_closed_loop_state();
  void check_hardware_estop();
  bool protection_release_ready();
  void record_stop_event(uint32_t reason);
  void diagnostics_publish();
  //void odom_hs_run();
  void odom_ms_run();
  void odom_ls_run();
  void odom_publish();
  void connect();
  bool safe_serial_write(const std::string &cmd);

  void update_parameters();
  int run();

  //subscriber
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdvel_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub;

  //publisher
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<roboteq_ros2_driver::msg::RoboteqStatus>::SharedPtr status_pub;



};

}





#endif
