// offboard_control_backstepping.cpp
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>

#include <chrono>
#include <cmath>
#include <algorithm>

using namespace std::chrono_literals;

class BacksteppingControl : public rclcpp::Node
{
public:
  BacksteppingControl()
  : Node("backstepping_control_x500"),
    target_x_(0.0), target_y_(0.0), target_z_(-10.0),
    yaw_ref_(0.0),
    m_(2.0), Jx_(0.0216667), Jy_(0.0216667), Jz_(0.04), g_(9.81),
    k1_z_(4.0), k2_z_(2.5), k1_xy_(1.5),
    k_phi1_(8.0), k_phi2_(2.0),
    k_theta1_(8.0), k_theta2_(2.0),
    k_psi1_(4.0), k_psi2_(1.0),
    counter_(0)
  {
    // QoS
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
      .best_effort()
      .transient_local();

    // Publishers
    ocm_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", qos);
    cmd_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", qos);
    torque_pub_ = create_publisher<px4_msgs::msg::VehicleTorqueSetpoint>("/fmu/in/vehicle_torque_setpoint", qos);
    thrust_pub_ = create_publisher<px4_msgs::msg::VehicleThrustSetpoint>("/fmu/in/vehicle_thrust_setpoint", qos);

    // Subscribers
    pos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", qos,
      [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg){
        pos_x_ = msg->x;
        pos_y_ = msg->y;
        pos_z_ = msg->z;
        vel_x_ = msg->vx;
        vel_y_ = msg->vy;
        vel_z_ = msg->vz;
        roll_  = msg->roll;
        pitch_ = msg->pitch;
        yaw_   = msg->yaw;
      });

    stat_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", qos,
      [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg){
        p_ = msg->roll_rate;
        q_ = msg->pitch_rate;
        r_ = msg->yaw_rate;
      });

    // Timer
    timer_ = create_wall_timer(100ms, std::bind(&BacksteppingControl::control_loop, this));
  }

private:
  void control_loop()
  {
    publish_offboard_mode();
    arm_and_offboard();

    // Position errors (current - target)
    double ex = pos_x_ - target_x_;
    double ey = pos_y_ - target_y_;
    double ez = pos_z_ - target_z_;

    // Velocity errors = current velocity
    double evx = vel_x_;
    double evy = vel_y_;
    double evz = vel_z_;

    // 1) Altitude backstepping → total thrust U1
    double alpha_z = evz + k1_z_ * ez;
    double U1 = m_ * (g_ - k2_z_ * alpha_z);
    double U1_norm = std::clamp(U1 / (m_ * g_), 0.0, 1.0);

    // 2) Horizontal backstepping → desired roll/pitch
    double alpha_x = evx + k1_xy_ * ex;
    double alpha_y = evy + k1_xy_ * ey;

    double sin_psi = std::sin(yaw_);
    double cos_psi = std::cos(yaw_);

    double phi_ref   = ( alpha_x * sin_psi - alpha_y * cos_psi ) / g_;
    double theta_ref = ( alpha_x * cos_psi + alpha_y * sin_psi ) / g_;

    // Attitude errors
    double e_phi   = roll_  - phi_ref;
    double e_phi_d = p_     - 0.0;
    double e_th    = pitch_ - theta_ref;
    double e_th_d  = q_     - 0.0;
    double e_psi   = yaw_   - yaw_ref_;
    double e_psi_d = r_     - 0.0;

    // 3) Inner loop backstepping → torques U2,U3,U4
    double U2 = Jx_ * ( -k_phi1_ * e_phi   - k_phi2_ * e_phi_d );
    double U3 = Jy_ * ( -k_theta1_ * e_th  - k_theta2_ * e_th_d );
    double U4 = Jz_ * ( -k_psi1_ * e_psi   - k_psi2_ * e_psi_d );

    publish_setpoints(U2, U3, U4, U1_norm);

    if (counter_ < 20) {
      ++counter_;
    }
  }

  void publish_offboard_mode()
  {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.position     = false;
    msg.velocity     = false;
    msg.acceleration = false;
    msg.attitude     = false;
    msg.body_rate    = true;
    msg.timestamp    = this->now().nanoseconds() / 1000;
    ocm_pub_->publish(msg);
  }

  void arm_and_offboard()
  {
    if (counter_ == 10) {
      // set offboard mode
      px4_msgs::msg::VehicleCommand cmd{};
      cmd.command         = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
      cmd.param1          = 1.0;  // custom
      cmd.param2          = 6.0;  // OFFBOARD
      cmd.target_system   = 1;
      cmd.target_component= 1;
      cmd.source_system   = 1;
      cmd.source_component= 1;
      cmd.from_external   = true;
      cmd.timestamp       = this->now().nanoseconds() / 1000;
      cmd_pub_->publish(cmd);

      // arm
      cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
      cmd.param1  = 1.0;
      cmd_pub_->publish(cmd);
    }
  }

  void publish_setpoints(double U2, double U3, double U4, double U1_norm)
  {
    px4_msgs::msg::VehicleTorqueSetpoint torque{};
    torque.timestamp = this->now().nanoseconds() / 1000;
    torque.xyz[0] = U2;  // roll torque (Nm)
    torque.xyz[1] = U3;  // pitch torque (Nm)
    torque.xyz[2] = U4;  // yaw torque (Nm)
    torque_pub_->publish(torque);

    px4_msgs::msg::VehicleThrustSetpoint thrust{};
    thrust.timestamp = this->now().nanoseconds() / 1000;
    thrust.xyz[0] = 0.0f;
    thrust.xyz[1] = 0.0f;
    thrust.xyz[2] = -static_cast<float>(U1_norm);  // NED: thrust along -Z (normalized 0..1)
    thrust_pub_->publish(thrust);
  }

  // Publishers / Subscribers
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr ocm_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr      cmd_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleTorqueSetpoint>::SharedPtr torque_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr thrust_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr         stat_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // state
  double pos_x_{0}, pos_y_{0}, pos_z_{0};
  double vel_x_{0}, vel_y_{0}, vel_z_{0};
  double roll_{0}, pitch_{0}, yaw_{0};
  double p_{0}, q_{0}, r_{0};

  // parameters
  const double target_x_, target_y_, target_z_, yaw_ref_;
  const double m_, Jx_, Jy_, Jz_, g_;
  const double k1_z_, k2_z_, k1_xy_;
  const double k_phi1_, k_phi2_, k_theta1_, k_theta2_, k_psi1_, k_psi2_;

  int counter_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BacksteppingControl>());
  rclcpp::shutdown();
  return 0;
}
