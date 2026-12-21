// Node uji kinematika (C++). Dipakai lewat GUI (manipulator_twin, tab FK/IK) atau terminal.
//
//  Terminal:
//   ros2 topic pub --once /kin/fk_cmd std_msgs/msg/Float64MultiArray "{data: [0, 45, 70, 0, 65, 0]}"
//   ros2 topic pub --once /kin/ik_goal geometry_msgs/msg/Point "{x: 0.30, y: 0.25, z: 0.12}"
//   ros2 service call /kinematics_tool/report std_srvs/srv/Trigger
//
//  GUI <-> node (semua Float64MultiArray, sudut dalam RADIAN kecuali disebut lain):
//   /kin/fk_query    [q1..q6]                     -> /kin/fk_result  [x y z roll pitch yaw tilt in_limits] (deg)
//   /kin/ik_query    [x y z mode yaw_deg]         -> /kin/ik_solutions (baris: q1..q6 pos_err_mm ori_err_deg yaw_deg dist_deg)
//                                                   waktu solver -> /kin/ik_duration_ms (ms)
//                    mode: 0 posisi saja, 1 gripper ke bawah (yaw bebas), 2 gripper ke bawah + yaw
//   /kin/move_joints [q1..q6]                     -> gerakkan robot ke sudut tsb
//   /kin/tcp_actual  PoseStamped (FK dari encoder, 10 Hz), /kin/status String (laporan)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iomanip>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/multi_array_dimension.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "manipulator_kinematics/chain_kinematics.hpp"
#include "manipulator_kinematics/urdf_chain_loader.hpp"

namespace
{
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr std::size_t kIkColumns = 10;

std::string errorCodeText(int code)
{
  switch (code) {
    case 0: return "SUCCESSFUL";
    case -1: return "INVALID_GOAL";
    case -2: return "INVALID_JOINTS";
    case -3: return "OLD_HEADER_TIMESTAMP";
    case -4: return "PATH_TOLERANCE_VIOLATED (robot tertinggal dari lintasan > toleransi trajectory)";
    case -5: return "GOAL_TOLERANCE_VIOLATED (tidak mencapai target dalam waktu / toleransi goal)";
    default: return "kode " + std::to_string(code);
  }
}
}  // namespace

class KinematicsToolNode : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using Array = std_msgs::msg::Float64MultiArray;

  // Target terakhir yang diperintahkan, dipakai untuk verifikasi.
  struct Goal
  {
    std::string kind;                 // "FK", "IK", atau "GUI"
    Eigen::VectorXd q;                // sudut sendi tujuan
    Eigen::Vector3d target_pos;       // posisi TCP yang diharapkan
    bool check_tool_down = false;     // IK mode tool_down
    Eigen::Vector3d expected_axis = Eigen::Vector3d::UnitZ();
  };

  KinematicsToolNode()
  : Node("kinematics_tool")
  {
    root_link_ = declare_parameter<std::string>("root_link", "world");
    tip_link_ = declare_parameter<std::string>("tip_link", "gripper_base_1");
    hold_joints_ = declare_parameter<std::vector<std::string>>(
      "hold_joints", std::vector<std::string>{"Revolute 17", "Revolute 18"});
    declare_parameter<bool>("include_hold_joints", false);
    declare_parameter<std::string>("controller_state_topic", "/arm_controller/controller_state");
    action_name_ = declare_parameter<std::string>(
      "action_name", "/arm_controller/follow_joint_trajectory");
    declare_parameter<std::string>("angle_unit", "deg");
    declare_parameter<std::string>("ik_mode", "tool_down");
    const bool enable_ik_solver = declare_parameter<bool>("enable_ik_solver", true);
    declare_parameter<bool>("dry_run", false);
    declare_parameter<double>("joint_speed", 0.5);
    declare_parameter<double>("min_move_time", 2.0);
    declare_parameter<double>("settle_time", 1.0);
    declare_parameter<double>("position_tolerance_mm", 5.0);
    declare_parameter<double>("orientation_tolerance_deg", 3.0);
    // Jarak dari origin gripper_base_1 ke ujung jari sepanjang sumbu pendekatan (m).
    declare_parameter<double>("gripper_tip_z", 0.1211);
    // TCP dimundurkan sekian meter dari ujung jari (1.5 cm).
    declare_parameter<double>("tcp_setback", 0.015);
    declare_parameter<int>("ik_max_solutions", 16);
    declare_parameter<int>("ik_seeds", 32);
    declare_parameter<int>("ik_seeds_per_yaw", 8);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, action_name_);

    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::String::SharedPtr msg) {onRobotDescription(msg->data);});

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          joint_positions_[msg->name[i]] = msg->position[i];
        }
      });

    controller_state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      get_parameter("controller_state_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](const control_msgs::msg::JointTrajectoryControllerState::SharedPtr msg) {
        if (controller_joints_ != msg->joint_names) {
          controller_joints_ = msg->joint_names;
          std::ostringstream os;
          for (const auto & n : controller_joints_) {os << "[" << n << "] ";}
          RCLCPP_INFO(get_logger(), "Controller memuat sendi: %s", os.str().c_str());
        }
      });

    fk_cmd_sub_ = create_subscription<Array>(
      "/kin/fk_cmd", 10, [this](const Array::SharedPtr msg) {onFkCommand(*msg);});
    if (enable_ik_solver) {
      ik_goal_sub_ = create_subscription<geometry_msgs::msg::Point>(
        "/kin/ik_goal", 10,
        [this](const geometry_msgs::msg::Point::SharedPtr msg) {onIkGoal(*msg);});
    }

    fk_query_sub_ = create_subscription<Array>(
      "/kin/fk_query", 10, [this](const Array::SharedPtr msg) {onFkQuery(*msg);});
    if (enable_ik_solver) {
      ik_query_sub_ = create_subscription<Array>(
        "/kin/ik_query", 10, [this](const Array::SharedPtr msg) {onIkQuery(*msg);});
    }
    move_sub_ = create_subscription<Array>(
      "/kin/move_joints", 10, [this](const Array::SharedPtr msg) {onMoveJoints(*msg);});

    fk_result_pub_ = create_publisher<Array>("/kin/fk_result", 10);
    ik_solutions_pub_ = create_publisher<Array>("/kin/ik_solutions", 10);
    ik_duration_pub_ = create_publisher<std_msgs::msg::Float64>("/kin/ik_duration_ms", 10);
    tcp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/kin/tcp_actual", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/kin/status", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/kin/markers", 10);

    report_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/report",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->message = buildReport(last_goal_);
        response->success = true;
        say(response->message);
      });

    live_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {publishLive();});

    RCLCPP_INFO(
      get_logger(), "Menunggu /robot_description (root=%s, tip=%s) ...",
      root_link_.c_str(), tip_link_.c_str());
  }

private:
  // ------------------------------------------------------------- utilitas
  void say(const std::string & text)
  {
    RCLCPP_INFO(get_logger(), "\n%s", text.c_str());
    std_msgs::msg::String m;
    m.data = text;
    status_pub_->publish(m);
  }

  void applyTcpOffset()
  {
    const double z = get_parameter("gripper_tip_z").as_double() -
      get_parameter("tcp_setback").as_double();
    chain_->setTcpOffset(Eigen::Vector3d(0.0, 0.0, z));
  }

  bool currentArmQ(Eigen::VectorXd & q) const
  {
    q.resize(chain_->dof());
    for (std::size_t i = 0; i < chain_->dof(); ++i) {
      const auto it = joint_positions_.find(chain_->jointNames()[i]);
      if (it == joint_positions_.end()) {return false;}
      q[i] = it->second;
    }
    return true;
  }

  bool chainReady()
  {
    if (!chain_) {
      RCLCPP_WARN(get_logger(), "Rantai kinematika belum siap (belum menerima /robot_description).");
      return false;
    }
    applyTcpOffset();
    return true;
  }

  bool readyToMove()
  {
    if (!chainReady()) {return false;}
    Eigen::VectorXd q;
    if (!currentArmQ(q)) {
      RCLCPP_WARN(get_logger(), "Belum menerima /joint_states untuk semua sendi lengan.");
      return false;
    }
    return true;
  }

  void onRobotDescription(const std::string & xml)
  {
    if (chain_) {return;}
    std::string error;
    auto chain = manipulator_kinematics::buildChainFromUrdf(xml, root_link_, tip_link_, &error);
    if (!chain) {
      RCLCPP_ERROR(get_logger(), "Gagal membangun rantai kinematika: %s", error.c_str());
      return;
    }
    chain_ = std::move(chain);
    applyTcpOffset();
    std::ostringstream os;
    for (const auto & n : chain_->jointNames()) {os << "[" << n << "] ";}
    RCLCPP_INFO(
      get_logger(), "Rantai kinematika siap, %zu sendi: %s | TCP offset z = %.3f m",
      chain_->dof(), os.str().c_str(), chain_->tcpOffset().z());
  }

  // ----------------------------------------------------------- GUI: query
  void onFkQuery(const Array & msg)
  {
    if (!chainReady()) {return;}
    const std::size_t n = chain_->dof();
    if (msg.data.size() != n) {return;}
    Eigen::VectorXd q(n);
    for (std::size_t i = 0; i < n; ++i) {q[i] = msg.data[i];}
    const Eigen::Isometry3d T = chain_->forward(q);
    const Eigen::Matrix3d R = T.linear();

    Array out;
    out.data = {
      T.translation().x(), T.translation().y(), T.translation().z(),
      std::atan2(R(2, 1), R(2, 2)) * kRad2Deg,
      std::asin(std::clamp(-R(2, 0), -1.0, 1.0)) * kRad2Deg,
      std::atan2(R(1, 0), R(0, 0)) * kRad2Deg,
      std::acos(std::clamp(-R(2, 2), -1.0, 1.0)) * kRad2Deg,
      chain_->withinLimits(q) ? 1.0 : 0.0};
    fk_result_pub_->publish(out);
  }

  void onIkQuery(const Array & msg)
  {
    if (!chainReady()) {return;}
    if (msg.data.size() < 5) {
      RCLCPP_ERROR(get_logger(), "/kin/ik_query butuh [x y z mode yaw_deg].");
      return;
    }
    const Eigen::Vector3d target(msg.data[0], msg.data[1], msg.data[2]);
    const int mode = static_cast<int>(std::lround(msg.data[3]));
    const double yaw_deg = msg.data[4];

    manipulator_kinematics::IkOptions opt;
    if (mode == 0) {
      opt.mode = manipulator_kinematics::IkMode::kPositionOnly;
    } else if (mode == 2) {
      opt.mode = manipulator_kinematics::IkMode::kFullPose;
      opt.target_rotation = manipulator_kinematics::ChainKinematics::toolDownRotation(yaw_deg * kDeg2Rad);
    } else {
      opt.mode = manipulator_kinematics::IkMode::kToolDown;
    }
    opt.seeds = static_cast<int>(get_parameter("ik_seeds").as_int());
    opt.seeds_per_yaw = static_cast<int>(get_parameter("ik_seeds_per_yaw").as_int());

    Eigen::VectorXd seed;
    const bool have_seed = currentArmQ(seed);
    if (!have_seed) {seed = Eigen::VectorXd::Zero(chain_->dof());}

    const std::size_t max_solutions =
      static_cast<std::size_t>(std::max<int64_t>(1, get_parameter("ik_max_solutions").as_int()));
    const auto ik_start = std::chrono::steady_clock::now();
    const auto sols = chain_->inverseAll(target, seed, opt, max_solutions);
    std::optional<manipulator_kinematics::IkResult> best;
    if (sols.empty()) {
      best = chain_->inverse(target, seed, opt);
    }
    const double duration_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - ik_start).count();

    Array out;
    out.layout.dim.resize(2);
    out.layout.dim[0].label = "solusi";
    out.layout.dim[0].size = sols.size();
    out.layout.dim[0].stride = sols.size() * kIkColumns;
    out.layout.dim[1].label = "kolom";
    out.layout.dim[1].size = kIkColumns;
    out.layout.dim[1].stride = kIkColumns;
    for (const auto & s : sols) {
      for (std::size_t i = 0; i < chain_->dof(); ++i) {out.data.push_back(s.q[i]);}
      out.data.push_back(s.position_error * 1000.0);
      out.data.push_back(s.orientation_error * kRad2Deg);
      out.data.push_back(s.yaw_deg);
      out.data.push_back((s.q - seed).cwiseAbs().maxCoeff() * kRad2Deg);
    }
    ik_solutions_pub_->publish(out);

    std_msgs::msg::Float64 duration_msg;
    duration_msg.data = duration_ms;
    ik_duration_pub_->publish(duration_msg);

    std::ostringstream os;
    os << std::fixed << std::setprecision(3) << "IK (" << target.x() << ", " << target.y() << ", "
       << target.z() << ") m, mode " << mode << ": ";
    if (sols.empty()) {
      os << "TIDAK ADA solusi (di luar jangkauan / batas sendi). Galat terbaik: posisi "
         << std::setprecision(1) << best->position_error * 1000.0 << " mm, orientasi "
         << best->orientation_error * kRad2Deg << " deg.";
    } else {
      os << sols.size() << " solusi ditemukan, diurutkan dari yang terdekat ke pose sekarang.";
    }
    say(os.str());
  }

  void onMoveJoints(const Array & msg)
  {
    if (!readyToMove()) {return;}
    const std::size_t n = chain_->dof();
    if (msg.data.size() != n) {
      RCLCPP_ERROR(get_logger(), "/kin/move_joints butuh %zu nilai.", n);
      return;
    }
    Eigen::VectorXd q(n);
    for (std::size_t i = 0; i < n; ++i) {q[i] = msg.data[i];}
    startFromJoints("GUI", q);
  }

  // ------------------------------------------------------- perintah terminal
  void onFkCommand(const Array & msg)
  {
    if (!readyToMove()) {return;}
    const std::size_t n = chain_->dof();
    if (msg.data.size() != n) {
      RCLCPP_ERROR(get_logger(), "/kin/fk_cmd butuh %zu nilai, diterima %zu.", n, msg.data.size());
      return;
    }
    const bool deg = get_parameter("angle_unit").as_string() == "deg";
    Eigen::VectorXd q(n);
    for (std::size_t i = 0; i < n; ++i) {q[i] = deg ? msg.data[i] * kDeg2Rad : msg.data[i];}
    startFromJoints("FK", q);
  }

  void onIkGoal(const geometry_msgs::msg::Point & msg)
  {
    if (!readyToMove()) {return;}
    Eigen::VectorXd seed;
    currentArmQ(seed);

    manipulator_kinematics::IkOptions opt;
    const std::string mode = get_parameter("ik_mode").as_string();
    opt.mode = (mode == "position_only") ? manipulator_kinematics::IkMode::kPositionOnly :
      manipulator_kinematics::IkMode::kToolDown;

    const Eigen::Vector3d target(msg.x, msg.y, msg.z);
    const auto r = chain_->inverse(target, seed, opt);

    if (!r.success) {
      std::ostringstream os;
      os << std::fixed << std::setprecision(3) << "IK GAGAL untuk (" << target.x() << ", "
         << target.y() << ", " << target.z() << ") mode=" << mode << ". Galat terbaik: posisi "
         << std::setprecision(1) << r.position_error * 1000.0 << " mm, orientasi "
         << r.orientation_error * kRad2Deg << " deg. Robot TIDAK digerakkan.";
      say(os.str());
      Goal g;
      g.kind = "IK";
      g.q = r.q;
      g.target_pos = target;
      last_goal_ = g;
      goal_reachable_ = false;
      last_verdict_ = "IK GAGAL (di luar jangkauan)";
      return;
    }
    Goal g;
    g.kind = "IK";
    g.q = r.q;
    g.target_pos = target;
    g.check_tool_down = (opt.mode == manipulator_kinematics::IkMode::kToolDown);
    execute(g);
  }

  void startFromJoints(const std::string & kind, const Eigen::VectorXd & q)
  {
    const std::size_t n = chain_->dof();
    if (!chain_->withinLimits(q)) {
      std::ostringstream os;
      for (std::size_t i = 0; i < n; ++i) {
        const auto & j = chain_->joints()[i];
        if (q[i] < j.lower || q[i] > j.upper) {
          os << "\n  " << j.name << ": " << q[i] * kRad2Deg << " deg di luar ["
             << j.lower * kRad2Deg << ", " << j.upper * kRad2Deg << "]";
        }
      }
      say("Perintah ditolak, sudut di luar batas sendi:" + os.str());
      return;
    }
    const Eigen::Isometry3d T = chain_->forward(q);
    Goal g;
    g.kind = kind;
    g.q = q;
    g.target_pos = T.translation();
    g.expected_axis = T.linear().col(2);
    execute(g);
  }

  // ------------------------------------------------------------ eksekusi
  void execute(const Goal & goal)
  {
    last_goal_ = goal;
    goal_reachable_ = true;
    last_verdict_ = "bergerak ...";

    std::ostringstream os;
    os << std::fixed << std::setprecision(2) << "=== " << goal.kind << " ===\n";
    for (std::size_t i = 0; i < chain_->dof(); ++i) {
      os << "  " << chain_->jointNames()[i] << ": " << goal.q[i] * kRad2Deg << " deg\n";
    }
    os << std::setprecision(4) << "  TCP tujuan (frame " << root_link_ << "): x=" << goal.target_pos.x()
       << " y=" << goal.target_pos.y() << " z=" << goal.target_pos.z() << " m";
    say(os.str());

    if (get_parameter("dry_run").as_bool()) {
      say("dry_run=true: robot tidak digerakkan.");
      last_verdict_ = "dry_run (tidak digerakkan)";
      return;
    }
    sendTrajectory(goal);
  }

  void sendTrajectory(const Goal & goal)
  {
    if (!action_client_->action_server_is_ready()) {
      say("Action server " + action_name_ + " belum siap. Cek controller sudah aktif.");
      last_verdict_ = "action server tidak siap";
      return;
    }

    // Susun daftar sendi persis seperti yang dimuat controller. Sendi di luar rantai
    // kinematika (misalnya jari) ditahan di posisi sekarang.
    std::map<std::string, double> goal_q;
    for (std::size_t i = 0; i < chain_->dof(); ++i) {goal_q[chain_->jointNames()[i]] = goal.q[i];}
    auto hold = [this](const std::string & n) {
        const auto it = joint_positions_.find(n);
        return it != joint_positions_.end() ? it->second : 0.0;
      };

    std::vector<std::string> names;
    std::vector<double> positions;
    if (!controller_joints_.empty()) {
      for (const auto & n : chain_->jointNames()) {
        if (std::find(controller_joints_.begin(), controller_joints_.end(), n) ==
          controller_joints_.end())
        {
          say("Controller tidak memuat sendi '" + n + "'. Perintah dibatalkan.");
          last_verdict_ = "daftar sendi controller tidak cocok";
          return;
        }
      }
      for (const auto & n : controller_joints_) {
        const auto it = goal_q.find(n);
        names.push_back(n);
        positions.push_back(it != goal_q.end() ? it->second : hold(n));
      }
    } else {
      RCLCPP_WARN(
        get_logger(), "Belum menerima %s, daftar sendi ditebak dari parameter.",
        get_parameter("controller_state_topic").as_string().c_str());
      for (std::size_t i = 0; i < chain_->dof(); ++i) {
        names.push_back(chain_->jointNames()[i]);
        positions.push_back(goal.q[i]);
      }
      if (get_parameter("include_hold_joints").as_bool()) {
        for (const auto & n : hold_joints_) {
          names.push_back(n);
          positions.push_back(hold(n));
        }
      }
    }

    Eigen::VectorXd q_now;
    double max_delta = 3.14159;
    if (currentArmQ(q_now)) {max_delta = (goal.q - q_now).cwiseAbs().maxCoeff();}
    const double duration = std::max(
      get_parameter("min_move_time").as_double(),
      max_delta / std::max(get_parameter("joint_speed").as_double(), 1e-3));

    FollowJointTrajectory::Goal goal_msg;
    std::string sent_names;
    for (std::size_t i = 0; i < names.size(); ++i) {
      goal_msg.trajectory.joint_names.push_back(names[i]);
      sent_names += "[" + names[i] + "] ";
    }
    // Profil min-jerk dari posisi sekarang ke tujuan, lengkap dengan kecepatan tiap titik.
    // Kecepatan ini penting untuk controller dengan command interface velocity
    // (feed-forward); untuk mode position tidak mengganggu.
    std::vector<double> start(names.size());
    for (std::size_t i = 0; i < names.size(); ++i) {start[i] = hold(names[i]);}
    const int steps = std::max(2, static_cast<int>(std::ceil(duration / 0.1)));
    for (int k = 1; k <= steps; ++k) {
      const double tau = static_cast<double>(k) / steps;
      const double s_pos = tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau);
      const double s_vel = tau * tau * (30.0 - 60.0 * tau + 30.0 * tau * tau) / duration;
      trajectory_msgs::msg::JointTrajectoryPoint point;
      for (std::size_t i = 0; i < names.size(); ++i) {
        const double delta = positions[i] - start[i];
        point.positions.push_back(start[i] + delta * s_pos);
        point.velocities.push_back(delta * s_vel);
      }
      point.time_from_start = rclcpp::Duration::from_seconds(duration * tau);
      goal_msg.trajectory.points.push_back(point);
    }

    const std::uint64_t id = ++command_id_;
    result_received_ = false;
    rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
    options.result_callback = [this, id](const GoalHandle::WrappedResult & result) {
        if (id != command_id_) {return;}  // sudah digantikan perintah baru
        result_received_ = true;
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "Controller melaporkan gerakan selesai.");
            break;
          case rclcpp_action::ResultCode::ABORTED:
            say(
              "Controller ABORTED: " +
              (result.result ? errorCodeText(result.result->error_code) : std::string("?")) +
              (result.result && !result.result->error_string.empty() ?
              " | " + result.result->error_string : std::string()) +
              "\nTetap diverifikasi dari /joint_states.");
            break;
          default:
            RCLCPP_WARN(get_logger(), "Gerakan dibatalkan / hasil tidak dikenal.");
        }
        scheduleVerification(id);
      };
    RCLCPP_INFO(get_logger(), "Mengirim trajectory, durasi %.1f s ...", duration);
    goal_future_ = action_client_->async_send_goal(goal_msg, options);

    // Pastikan penolakan / kebisuan controller terlihat, bukan diam saja.
    goal_check_timer_ = create_wall_timer(
      std::chrono::milliseconds(1500), [this, id, sent_names]() {
        goal_check_timer_->cancel();
        if (id != command_id_) {return;}
        if (goal_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
          say(
            "Action server TIDAK merespons dalam 1.5 s. Cek: ros2 control list_controllers, "
            "dan pastikan /clock berjalan (Gazebo tidak pause).");
          return;
        }
        if (!goal_future_.get()) {
          say(
            "Goal DITOLAK oleh controller.\nSendi yang dikirim: " + sent_names +
            "\nBandingkan dengan: ros2 param get /arm_controller joints");
          last_verdict_ = "goal ditolak controller";
        } else {
          RCLCPP_INFO(get_logger(), "Goal diterima controller, menunggu gerakan selesai.");
        }
      });

    const double wait_s = duration * 2.0 + 5.0;
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(wait_s * 1000.0)), [this, id, wait_s]() {
        watchdog_timer_->cancel();
        if (id != command_id_ || result_received_) {return;}
        std::ostringstream os;
        os << "Tidak ada hasil dari controller setelah " << std::fixed << std::setprecision(0)
           << wait_s << " s. Robot kemungkinan tidak bergerak: cek /clock maju, controller aktif, "
           << "dan /joint_states berubah.";
        say(os.str());
        say(buildReport(last_goal_));
      });
  }

  void scheduleVerification(std::uint64_t id)
  {
    const int ms = static_cast<int>(get_parameter("settle_time").as_double() * 1000.0);
    verify_timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(ms, 1)), [this, id]() {
        verify_timer_->cancel();
        if (id != command_id_) {return;}
        say(buildReport(last_goal_));
      });
  }

  // ----------------------------------------------------------- verifikasi
  std::string buildReport(const std::optional<Goal> & goal)
  {
    std::ostringstream os;
    os << std::fixed;
    if (!chain_) {return "Rantai kinematika belum siap.";}
    Eigen::VectorXd q_meas;
    if (!currentArmQ(q_meas)) {return "Belum ada /joint_states.";}
    applyTcpOffset();

    const Eigen::Isometry3d T = chain_->forward(q_meas);
    const Eigen::Vector3d p = T.translation();
    const Eigen::Vector3d axis = T.linear().col(2);
    const double tilt_deg = std::acos(std::clamp(-axis.z(), -1.0, 1.0)) * kRad2Deg;

    os << "=== LAPORAN POSISI ===\n";
    os << std::setprecision(4) << "TCP terukur (FK dari encoder): x=" << p.x() << " y=" << p.y()
       << " z=" << p.z() << " m\n";
    os << std::setprecision(1) << "Sumbu gripper: sudut terhadap -Z = " << tilt_deg << " deg\n";

    // Silang-cek FK sendiri terhadap TF dari robot_state_publisher.
    try {
      const auto tf = tf_buffer_->lookupTransform(root_link_, tip_link_, tf2::TimePointZero);
      const Eigen::Vector3d p_tf(
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
      const Eigen::Vector3d p_flange = p - T.linear() * chain_->tcpOffset();
      const double diff_mm = (p_flange - p_tf).norm() * 1000.0;
      os << std::setprecision(3) << "Silang-cek FK vs TF (" << tip_link_ << "): selisih " << diff_mm
         << " mm  " << (diff_mm < 1.0 ? "[FK sendiri cocok]" : "[CEK FK / URDF!]") << "\n";
    } catch (const std::exception & e) {
      os << "Silang-cek TF tidak tersedia (" << e.what() << ")\n";
    }

    if (!goal) {
      os << "Belum ada target yang dikirim.";
      return os.str();
    }

    const double pos_tol = get_parameter("position_tolerance_mm").as_double();
    const double ori_tol = get_parameter("orientation_tolerance_deg").as_double();
    const double pos_err_mm = (p - goal->target_pos).norm() * 1000.0;

    double ori_err_deg = 0.0;
    if (goal->check_tool_down) {
      ori_err_deg = tilt_deg;
    } else if (goal->kind != "IK") {
      ori_err_deg = std::acos(std::clamp(axis.dot(goal->expected_axis), -1.0, 1.0)) * kRad2Deg;
    }

    os << std::setprecision(4) << "Target (" << goal->kind << "):       x=" << goal->target_pos.x()
       << " y=" << goal->target_pos.y() << " z=" << goal->target_pos.z() << " m\n";
    os << std::setprecision(2) << "Galat posisi: " << pos_err_mm << " mm (toleransi " << pos_tol
       << ")   galat orientasi: " << ori_err_deg << " deg (toleransi " << ori_tol << ")\n";
    os << "Galat sendi (terukur - tujuan, deg):";
    double max_joint_err = 0.0;
    for (std::size_t i = 0; i < chain_->dof(); ++i) {
      const double e = (q_meas[i] - goal->q[i]) * kRad2Deg;
      max_joint_err = std::max(max_joint_err, std::fabs(e));
      os << "  " << chain_->jointNames()[i] << "=" << e;
    }
    os << "\n";

    const bool pass = goal_reachable_ && pos_err_mm <= pos_tol && ori_err_deg <= ori_tol;
    last_verdict_ = std::string(pass ? "SAMPAI" : "BELUM SAMPAI") + " (" +
      std::to_string(static_cast<int>(std::lround(pos_err_mm))) + " mm)";
    os << "HASIL: " << (pass ? "SAMPAI di titik target" : "BELUM sampai / di luar toleransi");
    if (!pass && max_joint_err > 1.0) {
      os << "\n  Petunjuk: galat sendi masih besar, robot mungkin belum selesai bergerak "
         << "atau controller tidak mencapai target.";
    }
    return os.str();
  }

  // ------------------------------------------------- publikasi live + marker
  visualization_msgs::msg::Marker makeSphere(
    int id, const Eigen::Vector3d & p, double r, float R, float G, float B) const
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = root_link_;
    m.header.stamp = now();
    m.ns = "kin";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = p.x();
    m.pose.position.y = p.y();
    m.pose.position.z = p.z();
    m.pose.orientation.w = 1.0;
    m.scale.x = r;
    m.scale.y = r;
    m.scale.z = r;
    m.color.r = R;
    m.color.g = G;
    m.color.b = B;
    m.color.a = 0.9f;
    return m;
  }

  void publishLive()
  {
    if (!chain_) {return;}
    applyTcpOffset();
    visualization_msgs::msg::MarkerArray arr;
    Eigen::VectorXd q;
    if (currentArmQ(q)) {
      const Eigen::Isometry3d T = chain_->forward(q);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = root_link_;
      pose.header.stamp = now();
      pose.pose.position.x = T.translation().x();
      pose.pose.position.y = T.translation().y();
      pose.pose.position.z = T.translation().z();
      const Eigen::Quaterniond quat(T.linear());
      pose.pose.orientation.x = quat.x();
      pose.pose.orientation.y = quat.y();
      pose.pose.orientation.z = quat.z();
      pose.pose.orientation.w = quat.w();
      tcp_pub_->publish(pose);
      arr.markers.push_back(makeSphere(1, T.translation(), 0.02, 0.1f, 0.4f, 1.0f));
    }
    if (last_goal_) {
      // hijau = target terjangkau, merah = target di luar jangkauan
      arr.markers.push_back(
        makeSphere(
          0, last_goal_->target_pos, 0.025, goal_reachable_ ? 0.1f : 1.0f,
          goal_reachable_ ? 0.9f : 0.1f, 0.1f));
      auto text = makeSphere(2, last_goal_->target_pos + Eigen::Vector3d(0, 0, 0.06), 0.03, 1, 1, 1);
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.text = last_verdict_;
      arr.markers.push_back(text);
    }
    marker_pub_->publish(arr);
  }

  // --------------------------------------------------------------- anggota
  std::string root_link_, tip_link_, action_name_;
  std::vector<std::string> hold_joints_;

  std::unique_ptr<manipulator_kinematics::ChainKinematics> chain_;
  std::map<std::string, double> joint_positions_;
  std::optional<Goal> last_goal_;
  bool goal_reachable_ = true;
  std::string last_verdict_;
  std::uint64_t command_id_ = 0;
  bool result_received_ = false;
  std::vector<std::string> controller_joints_;
  std::shared_future<GoalHandle::SharedPtr> goal_future_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<Array>::SharedPtr fk_cmd_sub_, fk_query_sub_, ik_query_sub_, move_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr ik_goal_sub_;
  rclcpp::Publisher<Array>::SharedPtr fk_result_pub_, ik_solutions_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr ik_duration_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr report_srv_;
  rclcpp::TimerBase::SharedPtr live_timer_;
  rclcpp::TimerBase::SharedPtr verify_timer_;
  rclcpp::TimerBase::SharedPtr goal_check_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr
    controller_state_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KinematicsToolNode>());
  rclcpp::shutdown();
  return 0;
}
