// Copyright 2026 Alejandro Daniel José Gómez Flórez.
// Licensed under the MIT License.
//
// Drives the EAV24 in the simulator through its own controls, and reads back
// what the car did.
//
// The car's controller runs in the simulator, beside its physics: this node
// is the driver. It sends a throttle, a brake and a steering command on
// `inputs_topic` (sensor_msgs/Joy, axes in that order), phase after phase of
// a script, and reads the car's joints (`joint_states_topic`) and its true
// pose (`pose_topic`), which the simulator publishes every tick with the
// simulation time on them. A pose and the joints of the same instant make a
// sample; each sample is answered with the controls of the phase in force, so
// the driver keeps the simulator's time, paused when it pauses.
//
// First it checks that the line works: it waits for both topics and starts
// only once `settle_samples` samples have come in, saying what it has heard
// meanwhile. At the end it writes every sample (samples.csv) and, per phase,
// speed, acceleration, wheel slip and the friction the tyres used
// (summary.json) into `output_dir`, and logs the same.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "angy_eav24/friction_metrics.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"

namespace angy_eav24
{

namespace
{
using SteadyClock = std::chrono::steady_clock;

int64_t nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

std::string number(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream out;
  out << std::setprecision(6) << v;
  return out.str();
}

std::string quoted(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

/// What one topic has carried so far.
struct Traffic
{
  int count{0};
  double first_stamp{std::numeric_limits<double>::quiet_NaN()};
  double last_stamp{std::numeric_limits<double>::quiet_NaN()};
  std::optional<SteadyClock::time_point> first_wall;
  SteadyClock::time_point last_wall;

  void heard(double stamp)
  {
    const auto now = SteadyClock::now();
    if (count == 0) {
      first_stamp = stamp;
      first_wall = now;
    }
    last_stamp = stamp;
    last_wall = now;
    ++count;
  }

  /// Messages per second of simulation time.
  double sim_rate() const
  {
    const double span = last_stamp - first_stamp;
    return count > 1 && span > 0.0 ? (count - 1) / span : std::numeric_limits<double>::quiet_NaN();
  }

  /// Messages per second of wall time.
  double wall_rate() const
  {
    if (count < 2 || !first_wall) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double span = std::chrono::duration<double>(last_wall - *first_wall).count();
    return span > 0.0 ? (count - 1) / span : std::numeric_limits<double>::quiet_NaN();
  }

  std::string json() const
  {
    return "{\"messages\": " + std::to_string(count) + ", \"per_sim_second\": " +
           number(sim_rate()) +
           ", \"per_wall_second\": " + number(wall_rate()) + "}";
  }
};
}  // namespace

class ManeuverNode : public rclcpp::Node
{
public:
  ManeuverNode()
  : Node("eav24_maneuvers")
  {
    inputs_topic_ = declare_parameter<std::string>("inputs_topic", "/eav24/controller_inputs");
    const auto joint_states_topic =
      declare_parameter<std::string>("joint_states_topic", "/eav24/joint_states");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/eav24/pose");
    const auto clock_topic = declare_parameter<std::string>("clock_topic", "/clock");
    wheel_joints_ = declare_parameter<std::vector<std::string>>(
      "wheel_joints", {"rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_wheel_joint",
        "front_right_wheel_joint"});
    steering_joints_ = declare_parameter<std::vector<std::string>>(
      "steering_joints", {"front_left_steering_joint", "front_right_steering_joint"});
    if (wheel_joints_.size() != 4 || steering_joints_.size() != 2) {
      throw std::invalid_argument(
              "wheel_joints must name 4 joints (rear left, rear right, front left, front right) and "
              "steering_joints 2 (left, right)");
    }

    vehicle_.wheel_radius_m = declare_parameter<double>("wheel_radius_m", 0.0);
    vehicle_.wheelbase_m = declare_parameter<double>("wheelbase_m", 0.0);
    vehicle_.mass_kg = declare_parameter<double>("mass_kg", 0.0);
    vehicle_.cg_to_front_axle_m = declare_parameter<double>("cg_to_front_axle_m", 0.0);
    vehicle_.cg_height_m = declare_parameter<double>("cg_height_m", 0.0);
    vehicle_.wheel_inertia_front_kgm2 = declare_parameter<double>("wheel_inertia_front_kgm2", 0.0);
    vehicle_.wheel_inertia_rear_kgm2 = declare_parameter<double>("wheel_inertia_rear_kgm2", 0.0);
    vehicle_.traction_limit_axle_nm = declare_parameter<double>("traction_limit_axle_nm", 0.0);
    if (!(vehicle_.wheel_radius_m > 0.0)) {
      throw std::invalid_argument(
              "wheel_radius_m is not set: give the car's numbers with a parameters file "
              "(repo_scripts/launch_eav24.sh passes the private package's)");
    }
    ground_friction_ = declare_parameter<double>("ground_friction", 0.0);

    const auto names = declare_parameter<std::vector<std::string>>(
      "phase_names",
      {"rest", "throttle_70", "stop", "throttle", "brake", "roll", "turn", "stop_end"});
    const auto durations = declare_parameter<std::vector<double>>(
      "phase_durations_s", {2.0, 3.0, 4.0, 4.0, 3.0, 1.0, 4.0, 3.0});
    const auto throttle = declare_parameter<std::vector<double>>(
      "phase_throttle", {0.0, 0.7, 0.0, 1.0, 0.0, 0.4, 0.4, 0.0});
    const auto brake = declare_parameter<std::vector<double>>(
      "phase_brake", {0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0});
    const auto steering = declare_parameter<std::vector<double>>(
      "phase_steering", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0});
    const std::size_t n = names.size();
    if (n == 0 || durations.size() != n || throttle.size() != n || brake.size() != n ||
      steering.size() != n)
    {
      throw std::invalid_argument(
              "phase_names, phase_durations_s, phase_throttle, phase_brake and phase_steering must have "
              "the same, non-zero, length");
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (!(durations[i] > 0.0) || throttle[i] < 0.0 || throttle[i] > 1.0 || brake[i] < 0.0 ||
        brake[i] > 1.0 || steering[i] < -1.0 || steering[i] > 1.0)
      {
        throw std::invalid_argument(
                "phase \"" + names[i] +
                "\": its duration must be positive, throttle and brake in [0, 1], steering in [-1, 1]");
      }
      phases_.push_back({names[i], durations[i], {throttle[i], brake[i], steering[i]}});
    }

    settle_samples_ = declare_parameter<int>("settle_samples", 30);
    wait_timeout_s_ = declare_parameter<double>("wait_timeout_s", 0.0);
    output_dir_ = declare_parameter<std::string>("output_dir", "/tmp/angy_eav24");
    exit_when_done_ = declare_parameter<bool>("exit_when_done", true);

    const auto qos = rclcpp::QoS(10);
    inputs_pub_ = create_publisher<sensor_msgs::msg::Joy>(inputs_topic_, qos);
    joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, qos,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {on_joint_states(*msg);});
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_topic, qos,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_pose(*msg);});
    clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      clock_topic, qos, [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
        clock_.heard(nanoseconds(msg->clock) * 1e-9);
      });
    started_wall_ = SteadyClock::now();
    status_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {on_status();});

    RCLCPP_INFO(
      get_logger(),
      "eav24_maneuvers: waiting for %s and %s; will drive %zu phases (%.1f s) on %s",
      joint_states_topic.c_str(), pose_topic.c_str(), phases_.size(),
      script_duration(phases_), inputs_topic_.c_str());
  }

  int exit_code() const {return exit_code_;}

private:
  void on_joint_states(const sensor_msgs::msg::JointState & msg)
  {
    joints_.heard(nanoseconds(msg.header.stamp) * 1e-9);
    std::map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      index[msg.name[i]] = i;
    }
    std::vector<std::string> missing;
    for (const auto & name : wheel_joints_) {
      if (!index.count(name) || index[name] >= msg.velocity.size()) {
        missing.push_back(name);
      }
    }
    for (const auto & name : steering_joints_) {
      if (!index.count(name) || index[name] >= msg.position.size()) {
        missing.push_back(name);
      }
    }
    if (!missing.empty()) {
      if (!missing_joints_said_) {
        std::string list;
        for (const auto & name : missing) {
          list += (list.empty() ? "" : ", ") + name;
        }
        RCLCPP_ERROR(get_logger(), "the joint states lack %s; is this the EAV24?", list.c_str());
        missing_joints_said_ = true;
      }
      return;
    }
    JointReading reading;
    reading.stamp = nanoseconds(msg.header.stamp);
    for (std::size_t w = 0; w < 4; ++w) {
      reading.omega[w] = msg.velocity[index[wheel_joints_[w]]];
    }
    reading.delta_left = msg.position[index[steering_joints_[0]]];
    reading.delta_right = msg.position[index[steering_joints_[1]]];
    last_joints_ = reading;
    try_sample();
  }

  void on_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    pose_.heard(nanoseconds(msg.header.stamp) * 1e-9);
    const auto & q = msg.pose.pose.orientation;
    PoseReading reading;
    reading.stamp = nanoseconds(msg.header.stamp);
    reading.x = msg.pose.pose.position.x;
    reading.y = msg.pose.pose.position.y;
    reading.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    last_pose_ = reading;
    try_sample();
  }

  /// A pose and joints of the same instant, once: a sample.
  void try_sample()
  {
    if (!last_pose_ || !last_joints_ || last_pose_->stamp != last_joints_->stamp) {
      return;
    }
    if (last_sample_stamp_ && *last_sample_stamp_ >= last_pose_->stamp) {
      return;
    }
    last_sample_stamp_ = last_pose_->stamp;
    Sample s;
    s.t = last_pose_->stamp * 1e-9;
    s.x = last_pose_->x;
    s.y = last_pose_->y;
    s.yaw = last_pose_->yaw;
    s.omega = last_joints_->omega;
    s.delta_left = last_joints_->delta_left;
    s.delta_right = last_joints_->delta_right;
    if (previous_) {
      s.speed = speed_between(*previous_, s);
    }
    previous_ = s;
    step(s);
  }

  void step(Sample s)
  {
    if (done_) {
      return;
    }
    if (!t0_) {
      if (++settled_ < settle_samples_) {
        return;
      }
      t0_ = s.t;
      RCLCPP_INFO(
        get_logger(),
        "line up: %d samples; joint states %.1f/s, pose %.1f/s of simulation time, clock %d "
        "messages. Driving.",
        settled_, joints_.sim_rate(), pose_.sim_rate(), clock_.count);
    }
    const int index = phase_at(phases_, s.t - *t0_);
    if (index < 0) {
      finish(true);
      return;
    }
    if (index != current_phase_) {
      current_phase_ = index;
      const auto & p = phases_[index];
      RCLCPP_INFO(
        get_logger(), "t=%.2f s  %s: throttle %.2f, brake %.2f, steering %.2f (%.1f s)",
        s.t - *t0_, p.name.c_str(), p.inputs.throttle, p.inputs.brake, p.inputs.steering,
        p.duration_s);
    }
    s.phase = index;
    s.commanded = phases_[index].inputs;
    publish(s.commanded, s.t);
    watch_response(s);
    samples_.push_back(s);
  }

  /// How long, in simulation time, from the first throttle sent to the rear wheels answering.
  void watch_response(const Sample & s)
  {
    const double rear = 0.5 * (s.omega[kRearLeft] + s.omega[kRearRight]);
    if (!throttle_sent_at_ && s.commanded.throttle > 0.0) {
      throttle_sent_at_ = s.t;
      rear_at_throttle_ = rear;
    } else if (throttle_sent_at_ && !response_at_ && rear - rear_at_throttle_ > 0.5) {
      response_at_ = s.t;
      RCLCPP_INFO(
        get_logger(), "the rear wheels answered the throttle %.3f s of simulation time after it was sent",
        *response_at_ - *throttle_sent_at_);
    }
  }

  void publish(const Inputs & inputs, double stamp_s)
  {
    sensor_msgs::msg::Joy msg;
    msg.header.stamp.sec = static_cast<int32_t>(std::floor(stamp_s));
    msg.header.stamp.nanosec =
      static_cast<uint32_t>(std::llround((stamp_s - std::floor(stamp_s)) * 1e9) % 1000000000LL);
    msg.axes = {static_cast<float>(inputs.throttle), static_cast<float>(inputs.brake),
      static_cast<float>(inputs.steering)};
    inputs_pub_->publish(msg);
    ++sent_;
  }

  void on_status()
  {
    if (t0_ || done_) {
      return;
    }
    const double waited = std::chrono::duration<double>(SteadyClock::now() - started_wall_).count();
    RCLCPP_INFO(
      get_logger(),
      "waiting (%.0f s): joint states %d, pose %d, clock %d messages so far; start the scenario "
      "in the simulator and connect it to rosbridge",
      waited, joints_.count, pose_.count, clock_.count);
    if (wait_timeout_s_ > 0.0 && waited > wait_timeout_s_) {
      RCLCPP_ERROR(get_logger(), "nothing to drive after %.0f s: giving up", waited);
      finish(false);
    }
  }

  void finish(bool drove)
  {
    if (done_) {
      return;
    }
    done_ = true;
    status_timer_->cancel();
    if (drove) {
      publish({}, previous_ ? previous_->t : 0.0);  // let go of the controls
    }
    std::vector<PhaseSummary> summaries;
    for (std::size_t i = 0; i < phases_.size(); ++i) {
      summaries.push_back(summarize_phase(samples_, phases_[i], static_cast<int>(i), vehicle_));
    }
    log(summaries, drove);
    write(summaries, drove);
    exit_code_ = drove ? 0 : 1;
    if (exit_when_done_) {
      rclcpp::shutdown();
    }
  }

  void log(const std::vector<PhaseSummary> & summaries, bool drove)
  {
    RCLCPP_INFO(
      get_logger(),
      "line: joint states %d (%.1f/s sim, %.1f/s wall), pose %d (%.1f/s sim), clock %d, controls "
      "sent %d",
      joints_.count, joints_.sim_rate(), joints_.wall_rate(), pose_.count, pose_.sim_rate(),
      clock_.count, sent_);
    if (!drove) {
      return;
    }
    for (const auto & s : summaries) {
      std::ostringstream line;
      line << std::fixed << std::setprecision(3) << s.name << ": v " << s.speed_start << " -> "
           << s.speed_end << " m/s, a " << s.accel_m_s2 << " m/s^2";
      if (std::isfinite(s.expected_accel_m_s2)) {
        line << " (cap gives " << s.expected_accel_m_s2 << ")";
      }
      line << ", slip rear " << s.rear_slip_mean << " front " << s.front_slip_mean;
      if (std::isfinite(s.mu_used_longitudinal)) {
        line << ", mu used " << s.mu_used_longitudinal;
      }
      if (std::isfinite(s.yaw_rate_rad_s)) {
        line << ", yaw rate " << s.yaw_rate_rad_s << " (bicycle " << s.kinematic_yaw_rate_rad_s
             << "), lateral mu " << s.mu_used_lateral;
      }
      RCLCPP_INFO(get_logger(), "%s", line.str().c_str());
    }
    if (ground_friction_ > 0.0) {
      RCLCPP_INFO(
        get_logger(), "ground friction given: %.3f; compare with the mu used above",
        ground_friction_);
    }
  }

  void write(const std::vector<PhaseSummary> & summaries, bool drove)
  {
    namespace fs = std::filesystem;
    std::error_code error;
    fs::create_directories(output_dir_, error);
    if (error) {
      RCLCPP_ERROR(
        get_logger(), "cannot write to %s: %s", output_dir_.c_str(),
        error.message().c_str());
      return;
    }
    {
      std::ofstream csv(fs::path(output_dir_) / "samples.csv");
      csv << "t,phase,throttle,brake,steering,x,y,yaw,speed,omega_rl,omega_rr,omega_fl,omega_fr,"
        "delta_left,delta_right,slip_rear,slip_front\n";
      csv << std::setprecision(9);
      for (const auto & s : samples_) {
        const double rear =
          0.5 * (slip_ratio(s.omega[kRearLeft], vehicle_.wheel_radius_m, s.speed) +
          slip_ratio(s.omega[kRearRight], vehicle_.wheel_radius_m, s.speed));
        const double front =
          0.5 * (slip_ratio(s.omega[kFrontLeft], vehicle_.wheel_radius_m, s.speed) +
          slip_ratio(s.omega[kFrontRight], vehicle_.wheel_radius_m, s.speed));
        csv << s.t << ',' << phases_[s.phase].name << ',' << s.commanded.throttle << ','
            << s.commanded.brake << ',' << s.commanded.steering << ',' << s.x << ',' << s.y << ','
            << s.yaw << ',' << s.speed << ',' << s.omega[0] << ',' << s.omega[1] << ','
            << s.omega[2] << ',' << s.omega[3] << ',' << s.delta_left << ',' << s.delta_right
            << ',' << (std::isfinite(rear) ? std::to_string(rear) : "") << ','
            << (std::isfinite(front) ? std::to_string(front) : "") << '\n';
      }
    }
    std::ofstream json(fs::path(output_dir_) / "summary.json");
    json << "{\n  \"drove\": " << (drove ? "true" : "false") << ",\n";
    json << "  \"line\": {\n    \"joint_states\": " << joints_.json() << ",\n    \"pose\": "
         << pose_.json() << ",\n    \"clock\": " << clock_.json() << ",\n    \"controls_sent\": "
         << sent_ << ",\n    \"samples\": " << samples_.size()
         << ",\n    \"throttle_to_rear_wheels_s\": "
         << number(
      response_at_ && throttle_sent_at_ ? *response_at_ - *throttle_sent_at_ :
      std::numeric_limits<double>::quiet_NaN())
         << "\n  },\n";
    json << "  \"ground_friction_given\": "
         << number(
      ground_friction_ > 0.0 ? ground_friction_ : std::numeric_limits<double>::quiet_NaN())
         << ",\n  \"phases\": [\n";
    for (std::size_t i = 0; i < summaries.size(); ++i) {
      const auto & s = summaries[i];
      json << "    {\"name\": " << quoted(s.name) << ", \"throttle\": " << number(s.inputs.throttle)
           << ", \"brake\": " << number(s.inputs.brake) << ", \"steering\": "
           << number(s.inputs.steering) << ", \"samples\": " << s.samples
           << ", \"t_start_s\": " << number(s.t_start) << ", \"t_end_s\": " << number(s.t_end)
           << ", \"speed_start_m_s\": " << number(s.speed_start) << ", \"speed_end_m_s\": "
           << number(s.speed_end) << ", \"accel_m_s2\": " << number(s.accel_m_s2)
           << ", \"expected_accel_m_s2\": " << number(s.expected_accel_m_s2)
           << ", \"rear_slip_mean\": " << number(s.rear_slip_mean) << ", \"front_slip_mean\": "
           << number(s.front_slip_mean) << ", \"mu_used_longitudinal\": "
           << number(s.mu_used_longitudinal) << ", \"yaw_rate_rad_s\": " << number(s.yaw_rate_rad_s)
           << ", \"kinematic_yaw_rate_rad_s\": " << number(s.kinematic_yaw_rate_rad_s)
           << ", \"mu_used_lateral\": " << number(s.mu_used_lateral) << "}"
           << (i + 1 < summaries.size() ? "," : "") << "\n";
    }
    json << "  ]\n}\n";
    RCLCPP_INFO(get_logger(), "wrote %s/samples.csv and summary.json", output_dir_.c_str());
  }

  struct PoseReading
  {
    int64_t stamp{0};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };
  struct JointReading
  {
    int64_t stamp{0};
    std::array<double, 4> omega{{0.0, 0.0, 0.0, 0.0}};
    double delta_left{0.0};
    double delta_right{0.0};
  };

  std::string inputs_topic_;
  std::vector<std::string> wheel_joints_;
  std::vector<std::string> steering_joints_;
  Vehicle vehicle_;
  double ground_friction_{0.0};
  std::vector<Phase> phases_;
  int settle_samples_{30};
  double wait_timeout_s_{0.0};
  std::string output_dir_;
  bool exit_when_done_{true};

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr inputs_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  Traffic joints_;
  Traffic pose_;
  Traffic clock_;
  int sent_{0};
  bool missing_joints_said_{false};
  SteadyClock::time_point started_wall_;
  std::optional<PoseReading> last_pose_;
  std::optional<JointReading> last_joints_;
  std::optional<int64_t> last_sample_stamp_;
  std::optional<Sample> previous_;
  std::vector<Sample> samples_;
  int settled_{0};
  std::optional<double> t0_;
  int current_phase_{-1};
  std::optional<double> throttle_sent_at_;
  double rear_at_throttle_{0.0};
  std::optional<double> response_at_;
  bool done_{false};
  int exit_code_{0};
};

}  // namespace angy_eav24

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<angy_eav24::ManeuverNode>();
    rclcpp::spin(node);
    code = node->exit_code();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("eav24_maneuvers"), "%s", e.what());
    code = 2;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return code;
}
