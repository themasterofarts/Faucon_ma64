#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include <actuator_msgs/msg/actuators.hpp>
#include <rclcpp/rclcpp.hpp>

extern "C" {
#include "axm_mixer.h"
}

class AxiomMixerTestNode : public rclcpp::Node {
public:
  AxiomMixerTestNode() : Node("axiom_mixer_test_node") {
    const bool simulation_only =
      declare_parameter<bool>("simulation_only_acknowledged", false);
    const bool enable_output =
      declare_parameter<bool>("enable_actuator_output", false);
    test_axis_ = declare_parameter<std::string>("test_axis", "all");

    mass_kg_ = declare_parameter<double>("mass_kg", 2.064);
    roll_pitch_test_torque_ =
      declare_parameter<double>("roll_pitch_test_torque_nm", 0.01);
    yaw_test_torque_ =
      declare_parameter<double>("yaw_test_torque_nm", 0.01);
    hover_duration_sec_ = declare_parameter<double>("hover_duration_sec", 3.0);
    perturbation_duration_sec_ =
      declare_parameter<double>("perturbation_duration_sec", 0.5);
    recovery_duration_sec_ =
      declare_parameter<double>("recovery_duration_sec", 2.0);
    takeoff_burn_duration_sec_ =
      declare_parameter<double>("takeoff_burn_duration_sec", 0.5);
    takeoff_thrust_factor_ =
      declare_parameter<double>("takeoff_thrust_factor", 1.2);
    takeoff_brake_factor_ =
      declare_parameter<double>("takeoff_brake_factor", 0.8);

    config_.arm_length_m =
      declare_parameter<double>("arm_length_m", 0.174);
    config_.thrust_coefficient =
      declare_parameter<double>("thrust_coefficient", 8.54858e-6);
    config_.moment_constant =
      declare_parameter<double>("moment_constant", 0.016);
    config_.min_motor_speed_rad_s =
      declare_parameter<double>("min_motor_speed_rad_s", 0.0);
    config_.max_motor_speed_rad_s =
      declare_parameter<double>("max_motor_speed_rad_s", 1000.0);

    motor_pub_ =
      create_publisher<actuator_msgs::msg::Actuators>("/axiom/motor_speed", 10);

    if (!simulation_only || !enable_output) {
      RCLCPP_ERROR(
        get_logger(),
        "Aucune commande moteur publiee. Pour un test Gazebo uniquement, "
        "definir simulation_only_acknowledged:=true et enable_actuator_output:=true.");
      return;
    }

    if (!valid_parameters()) {
      RCLCPP_FATAL(get_logger(), "Parametres physiques du mixer invalides.");
      return;
    }

    if (test_axis_ != "all" && test_axis_ != "hover" &&
        test_axis_ != "takeoff" &&
        test_axis_ != "roll" && test_axis_ != "pitch" &&
        test_axis_ != "yaw") {
      RCLCPP_FATAL(
        get_logger(),
        "test_axis doit valoir all, hover, takeoff, roll, pitch ou yaw.");
      return;
    }

    if (test_axis_ == "hover") {
      add_phase({"hover au sol", hover_duration_sec_, 1.0, 0.0, 0.0, 0.0});
    } else {
      add_phase({
        "poussee de decollage", takeoff_burn_duration_sec_,
        takeoff_thrust_factor_, 0.0, 0.0, 0.0});
      const double brake_duration =
        takeoff_burn_duration_sec_ * (takeoff_thrust_factor_ - 1.0) /
        (1.0 - takeoff_brake_factor_);
      add_phase({
        "freinage vertical", brake_duration,
        takeoff_brake_factor_, 0.0, 0.0, 0.0});
      add_phase({"stationnaire", hover_duration_sec_, 1.0, 0.0, 0.0, 0.0});

      if (test_axis_ == "all") {
        add_axis_test("roll positif", roll_pitch_test_torque_, 0.0, 0.0);
        add_phase({"retour hover", recovery_duration_sec_, 1.0, 0.0, 0.0, 0.0});
        add_axis_test("pitch positif", 0.0, roll_pitch_test_torque_, 0.0);
        add_phase({"retour hover", recovery_duration_sec_, 1.0, 0.0, 0.0, 0.0});
        add_axis_test("yaw positif", 0.0, 0.0, yaw_test_torque_);
        add_phase({"retour hover", recovery_duration_sec_, 1.0, 0.0, 0.0, 0.0});
      } else if (test_axis_ != "takeoff") {
        if (test_axis_ == "roll") {
          add_axis_test("roll positif", roll_pitch_test_torque_, 0.0, 0.0);
        } else if (test_axis_ == "pitch") {
          add_axis_test("pitch positif", 0.0, roll_pitch_test_torque_, 0.0);
        } else {
          add_axis_test("yaw positif", 0.0, 0.0, yaw_test_torque_);
        }
        add_phase({"retour hover", recovery_duration_sec_, 1.0, 0.0, 0.0, 0.0});
      }
    }

    start_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&AxiomMixerTestNode::publish_test_phase, this));
    RCLCPP_WARN(
      get_logger(),
      "Test en boucle ouverte, reserve a Gazebo. Aucun controle d'attitude "
      "n'est actif; surveiller la simulation et l'arreter si necessaire.");
  }

private:
  struct Phase {
    const char *name;
    double duration_sec;
    double collective_thrust_factor;
    double roll_torque_nm;
    double pitch_torque_nm;
    double yaw_torque_nm;
  };

  bool valid_parameters() const {
    return std::isfinite(mass_kg_) && mass_kg_ > 0.0 &&
           std::isfinite(roll_pitch_test_torque_) &&
           roll_pitch_test_torque_ > 0.0 &&
           std::isfinite(yaw_test_torque_) && yaw_test_torque_ > 0.0 &&
           std::isfinite(hover_duration_sec_) && hover_duration_sec_ > 0.0 &&
           std::isfinite(perturbation_duration_sec_) &&
           perturbation_duration_sec_ > 0.0 &&
           std::isfinite(recovery_duration_sec_) && recovery_duration_sec_ > 0.0 &&
           std::isfinite(takeoff_burn_duration_sec_) &&
           takeoff_burn_duration_sec_ > 0.0 &&
           std::isfinite(takeoff_thrust_factor_) &&
           takeoff_thrust_factor_ > 1.0 &&
           std::isfinite(takeoff_brake_factor_) &&
           takeoff_brake_factor_ > 0.0 && takeoff_brake_factor_ < 1.0 &&
           std::isfinite(config_.arm_length_m) && config_.arm_length_m > 0.0 &&
           std::isfinite(config_.thrust_coefficient) &&
           config_.thrust_coefficient > 0.0 &&
           std::isfinite(config_.moment_constant) &&
           config_.moment_constant > 0.0 &&
           std::isfinite(config_.min_motor_speed_rad_s) &&
           config_.min_motor_speed_rad_s >= 0.0 &&
           std::isfinite(config_.max_motor_speed_rad_s) &&
           config_.max_motor_speed_rad_s > config_.min_motor_speed_rad_s;
  }

  void add_phase(const Phase &phase) {
    if (phase_count_ < phases_.size()) {
      phases_[phase_count_++] = phase;
    }
  }

  void add_axis_test(
    const char *name, double roll_torque_nm, double pitch_torque_nm,
    double yaw_torque_nm) {
    add_phase({
      name, perturbation_duration_sec_, 1.0,
      roll_torque_nm, pitch_torque_nm, yaw_torque_nm});
  }

  void publish_zero_command() {
    actuator_msgs::msg::Actuators message;
    message.velocity = {0.0, 0.0, 0.0, 0.0};
    motor_pub_->publish(message);
  }

  void publish_test_phase() {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - start_time_).count();
    double phase_start = 0.0;

    for (std::size_t i = 0; i < phase_count_; ++i) {
      const Phase &phase = phases_[i];
      if (elapsed < phase_start + phase.duration_sec) {
        if (i != current_phase_) {
          current_phase_ = i;
          RCLCPP_INFO(get_logger(), "Phase mixer : %s", phase.name);
        }

        const axm_wrench_t wrench{
          static_cast<float>(mass_kg_ * 9.81 * phase.collective_thrust_factor),
          static_cast<float>(phase.roll_torque_nm),
          static_cast<float>(phase.pitch_torque_nm),
          static_cast<float>(phase.yaw_torque_nm),
        };
        axm_motor_command_t command{};
        if (!axm_mixer_allocate(&config_, &wrench, &command)) {
          RCLCPP_ERROR(get_logger(), "Allocation mixer invalide; arret du test.");
          publish_zero_command();
          timer_->cancel();
          return;
        }
        if (command.saturated && !saturation_reported_) {
          RCLCPP_WARN(
            get_logger(),
            "Saturation moteur : la poussee ou les couples demandes ne sont pas atteints.");
          saturation_reported_ = true;
        }

        actuator_msgs::msg::Actuators message;
        for (std::size_t motor = 0; motor < AXM_MOTOR_COUNT; ++motor) {
          message.velocity.push_back(command.speed_rad_s[motor]);
        }
        motor_pub_->publish(message);
        return;
      }
      phase_start += phase.duration_sec;
    }

    publish_zero_command();
    RCLCPP_WARN(get_logger(), "Sequence terminee; commande moteur nulle publiee.");
    timer_->cancel();
  }

  axm_mixer_config_t config_{};
  double mass_kg_{0.0};
  double roll_pitch_test_torque_{0.0};
  double yaw_test_torque_{0.0};
  double hover_duration_sec_{0.0};
  double perturbation_duration_sec_{0.0};
  double recovery_duration_sec_{0.0};
  double takeoff_burn_duration_sec_{0.0};
  double takeoff_thrust_factor_{0.0};
  double takeoff_brake_factor_{0.0};
  std::string test_axis_;
  std::array<Phase, 9> phases_{};
  std::size_t phase_count_{0};
  std::size_t current_phase_{phases_.size()};
  bool saturation_reported_{false};
  std::chrono::steady_clock::time_point start_time_;
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr motor_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AxiomMixerTestNode>());
  rclcpp::shutdown();
  return 0;
}
