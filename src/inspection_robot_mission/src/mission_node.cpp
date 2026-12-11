// Multi-station inspection mission driven by BehaviorTree.CPP
//
// A station config lists a parking pose and exactly three arm poses. The node
// drives to each station, aligns the chassis, then calls the independent
// three_view_inspector service to move the arm and capture the three views.
// Movement starts from a confirmed stowed arm. The run manifest records
// missing views and stops that require operator intervention

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "inspection_interfaces/srv/inspect_three_views.hpp"
#include "inspection_interfaces/srv/set_arm_pose.hpp"
#include "nav2_behavior_tree/bt_service_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "yaml-cpp/yaml.h"

namespace
{

std::vector<double> parse_pose(const std::string & text)
{
  std::string normalized = text;
  for (char & character : normalized) {
    if (character == ',' || character == ';') {
      character = ' ';
    }
  }
  std::istringstream stream(normalized);
  std::vector<double> values;
  double value = 0.0;
  while (stream >> value) {
    values.push_back(value);
  }
  return values;
}

std::string format_pose(const std::vector<double> & values)
{
  std::ostringstream stream;
  for (size_t index = 0; index < values.size(); ++index) {
    if (index > 0) {
      stream << ", ";
    }
    stream << values[index];
  }
  return stream.str();
}

geometry_msgs::msg::PoseStamped make_pose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

std::string xml_escape(const std::string & text)
{
  std::string escaped;
  for (char character : text) {
    switch (character) {
      case '&': escaped += "&amp;"; break;
      case '<': escaped += "&lt;"; break;
      case '>': escaped += "&gt;"; break;
      case '"': escaped += "&quot;"; break;
      case '\'': escaped += "&apos;"; break;
      default: escaped += character; break;
    }
  }
  return escaped;
}

std::string yaml_quote(const std::string & text)
{
  std::string escaped;
  for (char character : text) {
    if (character == '\\' || character == '"') {
      escaped += '\\';
    }
    escaped += character;
  }
  return "\"" + escaped + "\"";
}

struct ViewConfig
{
  std::string name;
  std::string arm_pose;
};

struct StationConfig
{
  std::string name;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double approach_distance = 0.0;
  double approach_stop_margin = 0.035;
  bool has_face_yaw = false;
  double face_yaw = 0.0;
  std::vector<ViewConfig> views;
};

struct ViewResult
{
  std::string name;
  bool captured = false;
  std::string image;
  geometry_msgs::msg::PoseStamped camera;
};

struct StationResult
{
  StationConfig config;
  bool completed = false;
  std::vector<ViewResult> views;
};

std::vector<StationConfig> load_stations(const std::string & path)
{
  YAML::Node root = YAML::LoadFile(path);
  const YAML::Node stations = root["stations"];
  if (!stations || !stations.IsSequence() || stations.size() == 0) {
    throw std::runtime_error("站点配置缺少非空的 stations 列表：" + path);
  }

  std::vector<StationConfig> result;
  for (const auto & node : stations) {
    StationConfig station;
    station.name = node["name"] ? node["name"].as<std::string>() : "";
    const YAML::Node goal = node["goal"];
    if (station.name.empty() || !goal) {
      throw std::runtime_error("每个站点都需要 name 和 goal：" + path);
    }
    station.x = goal["x"] ? goal["x"].as<double>() : 0.0;
    station.y = goal["y"] ? goal["y"].as<double>() : 0.0;
    station.yaw = goal["yaw"] ? goal["yaw"].as<double>() : 0.0;
    if (node["approach_distance"]) {
      station.approach_distance = node["approach_distance"].as<double>();
      if (!std::isfinite(station.approach_distance) || station.approach_distance < 0.0) {
        throw std::runtime_error("站点 " + station.name + " 的 approach_distance 需要非负距离");
      }
    }
    if (node["approach_stop_margin"]) {
      station.approach_stop_margin = node["approach_stop_margin"].as<double>();
      if (!std::isfinite(station.approach_stop_margin) || station.approach_stop_margin < 0.0) {
        throw std::runtime_error("站点 " + station.name + " 的 approach_stop_margin 需要非负距离");
      }
    }
    if (node["face_yaw"]) {
      station.has_face_yaw = true;
      station.face_yaw = node["face_yaw"].as<double>();
    }

    const YAML::Node views = node["views"];
    if (!views || !views.IsSequence() || views.size() != 3) {
      throw std::runtime_error("站点 " + station.name + " 必须配置正好 3 个视角");
    }
    for (const auto & view_node : views) {
      ViewConfig view;
      view.name = view_node["name"] ? view_node["name"].as<std::string>() : "";
      if (view.name.empty()) {
        throw std::runtime_error("站点 " + station.name + " 存在没有 name 的视角");
      }
      const YAML::Node pose_node = view_node["arm_pose"];
      if (!pose_node) {
        throw std::runtime_error("视角 " + station.name + "/" + view.name + " 缺少 arm_pose");
      }
      if (pose_node.IsSequence()) {
        std::vector<double> values;
        for (const auto & value : pose_node) {
          values.push_back(value.as<double>());
        }
        view.arm_pose = format_pose(values);
      } else {
        view.arm_pose = pose_node.as<std::string>();
      }
      if (parse_pose(view.arm_pose).size() != 6) {
        throw std::runtime_error(
                "视角 " + station.name + "/" + view.name + " 的 arm_pose 需要 6 个关节角");
      }
      station.views.push_back(view);
    }
    result.push_back(station);
  }
  return result;
}

// Drive to the station with the arm already stowed, then settle
std::string station_nav_xml(const StationConfig & station, int nav_timeout_ms)
{
  std::ostringstream xml;
  xml << "<?xml version=\"1.0\"?>\n"
      << "<root main_tree_to_execute=\"StationNav\">\n"
      << "  <BehaviorTree ID=\"StationNav\">\n"
      << "    <Sequence name=\"StationNav\">\n"
      << "      <CheckStation station=\"" << xml_escape(station.name) << "\"/>\n"
      << "      <Timeout msec=\"" << nav_timeout_ms << "\">\n"
      << "        <RetryUntilSuccessful num_attempts=\"3\">\n"
      << "          <NavigateToPose goal=\"{goal}\" server_name=\"navigate_to_pose\"/>\n"
      << "        </RetryUntilSuccessful>\n"
      << "      </Timeout>\n"
      << "      <WaitUntilStopped/>\n"
      << "    </Sequence>\n"
      << "  </BehaviorTree>\n"
      << "</root>\n";
  return xml.str();
}

std::string align_tree_xml(double delta)
{
  std::ostringstream xml;
  xml << "<?xml version=\"1.0\"?>\n"
      << "<root main_tree_to_execute=\"Align\">\n"
      << "  <BehaviorTree ID=\"Align\">\n"
      << "    <Sequence name=\"AlignAndSettle\">\n"
      << "      <Timeout msec=\"30000\">\n"
      << "        <Spin spin_dist=\"" << delta << "\" server_name=\"spin\""
      << " server_timeout=\"10000\" time_allowance=\"25\"/>\n"
      << "      </Timeout>\n"
      << "      <WaitUntilStopped/>\n"
      << "    </Sequence>\n"
      << "  </BehaviorTree>\n"
      << "</root>\n";
  return xml.str();
}

std::string home_tree_xml()
{
  return "<?xml version=\"1.0\"?>\n"
         "<root main_tree_to_execute=\"GoHome\">\n"
         "  <BehaviorTree ID=\"GoHome\">\n"
         "    <Timeout msec=\"120000\">\n"
         "      <RetryUntilSuccessful num_attempts=\"3\">\n"
         "        <NavigateToPose goal=\"{home_goal}\" server_name=\"navigate_to_pose\"/>\n"
         "      </RetryUntilSuccessful>\n"
         "    </Timeout>\n"
         "  </BehaviorTree>\n"
         "</root>\n";
}

}  // namespace

class CheckStation : public BT::ConditionNode
{
public:
  CheckStation(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("station", "站点名称")};
  }

  BT::NodeStatus tick() override
  {
    std::string station;
    if (!getInput("station", station) || station.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

class WaitUntilStopped : public BT::StatefulActionNode
{
public:
  WaitUntilStopped(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    subscription_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](nav_msgs::msg::Odometry::SharedPtr message) {
        stamp_.emplace(message->header.stamp, node_->get_clock()->get_clock_type());
        linear_ = std::hypot(message->twist.twist.linear.x, message->twist.twist.linear.y);
        angular_ = std::abs(message->twist.twist.angular.z);
      });
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("max_linear", 0.02, "线速度阈值 m/s"),
            BT::InputPort<double>("max_angular", 0.05, "角速度阈值 rad/s"),
            BT::InputPort<double>("timeout", 5.0, "等待超时 s")};
  }

  BT::NodeStatus onStart() override
  {
    getInput("max_linear", max_linear_);
    getInput("max_angular", max_angular_);
    double timeout = 5.0;
    getInput("timeout", timeout);
    started_ = node_->now();
    deadline_ = started_ + rclcpp::Duration::from_seconds(timeout);
    stable_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    const rclcpp::Time now = node_->now();
    if (now > deadline_) {
      RCLCPP_WARN(node_->get_logger(), "WaitUntilStopped 超时");
      return BT::NodeStatus::FAILURE;
    }
    if (!stamp_ || *stamp_ < started_ || *stamp_ > now || (now - *stamp_).seconds() > 0.3) {
      stable_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
      return BT::NodeStatus::RUNNING;
    }
    if (linear_ <= max_linear_ && angular_ <= max_angular_) {
      if (stable_since_.nanoseconds() == 0) {
        stable_since_ = now;
      } else if ((now - stable_since_).seconds() >= 0.3) {
        return BT::NodeStatus::SUCCESS;
      }
    } else {
      stable_since_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Time started_;
  rclcpp::Time deadline_;
  rclcpp::Time stable_since_;
  double linear_ = 0.0;
  double angular_ = 0.0;
  double max_linear_ = 0.02;
  double max_angular_ = 0.05;
  std::optional<rclcpp::Time> stamp_;
};

class SetArmPoseAction
  : public nav2_behavior_tree::BtServiceNode<inspection_interfaces::srv::SetArmPose>
{
public:
  SetArmPoseAction(const std::string & name, const BT::NodeConfiguration & config)
  : BtServiceNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
        BT::InputPort<std::string>("pose", "逗号分隔的六个关节角"),
        BT::InputPort<double>("timeout", 6.0, "运动超时 s")});
  }

  void on_tick() override
  {
    std::string pose;
    double timeout = 6.0;
    if (!getInput("pose", pose) || !getInput("timeout", timeout)) {
      should_send_request_ = false;
      return;
    }
    const std::vector<double> values = parse_pose(pose);
    if (values.size() != 6) {
      RCLCPP_ERROR(node_->get_logger(), "SetArmPose 需要 6 个关节角，收到 %zu 个", values.size());
      should_send_request_ = false;
      return;
    }
    for (size_t index = 0; index < 6; ++index) {
      request_->positions[index] = values[index];
    }
    request_->timeout = timeout;
  }

  BT::NodeStatus on_completion(
    std::shared_ptr<inspection_interfaces::srv::SetArmPose::Response> response) override
  {
    if (!response->success) {
      RCLCPP_WARN(node_->get_logger(), "SetArmPose 失败：%s", response->message.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

class MissionNode : public rclcpp::Node
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using InspectThreeViewsService = inspection_interfaces::srv::InspectThreeViews;

  MissionNode()
  : Node("inspection_mission")
  {
    declare_parameter("autostart", false);
    declare_parameter("exit_after_run", false);
    declare_parameter("continue_on_failure", true);
    declare_parameter("nav_timeout_ms", 120000);
    declare_parameter("inspect_timeout_ms", 90000);
    declare_parameter("stations_file", "");
    declare_parameter("records_dir", "inspection_records");
    declare_parameter("home_x", 0.0);
    declare_parameter("home_y", 0.0);
    declare_parameter("home_yaw", 0.0);
    declare_parameter("home_pose", "0.0, 0.0, 0.0, 0.0, 0.0, 0.0");
  }

  void initialize()
  {
    home_pose_ = get_parameter("home_pose").as_string();
    const auto stow_pose = parse_pose(home_pose_);
    if (stow_pose.size() != 6) {
      throw std::runtime_error("home_pose 需要 6 个关节角");
    }
    continue_on_failure_ = get_parameter("continue_on_failure").as_bool();
    nav_timeout_ms_ = static_cast<int>(get_parameter("nav_timeout_ms").as_int());
    inspect_timeout_ms_ = static_cast<int>(get_parameter("inspect_timeout_ms").as_int());
    records_dir_ = std::filesystem::path(get_parameter("records_dir").as_string());

    std::string stations_file = get_parameter("stations_file").as_string();
    if (stations_file.empty()) {
      stations_file = ament_index_cpp::get_package_share_directory("inspection_robot_mission") +
        "/config/stations.yaml";
    }
    stations_file_ = stations_file;
    stations_ = load_stations(stations_file_);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    const std::string prefix = ament_index_cpp::get_package_prefix("nav2_behavior_tree");
    factory_.registerFromPlugin(prefix + "/lib/libnav2_navigate_to_pose_action_bt_node.so");
    factory_.registerFromPlugin(prefix + "/lib/libnav2_spin_action_bt_node.so");
    factory_.registerFromPlugin(prefix + "/lib/libnav2_drive_on_heading_bt_node.so");
    factory_.registerNodeType<CheckStation>("CheckStation");
    factory_.registerNodeType<WaitUntilStopped>("WaitUntilStopped");
    factory_.registerNodeType<SetArmPoseAction>("SetArmPose");
    factory_.registerNodeType<SetArmPoseAction>("RetractArm");

    inspect_client_ = create_client<InspectThreeViewsService>("/inspect/three_views");

    run_service_ = create_service<Trigger>(
      "/mission/run",
      [this](
        const std::shared_ptr<Trigger::Request>,
        std::shared_ptr<Trigger::Response> response) {
        if (!abort_reason_.empty()) {
          response->success = false;
          response->message = abort_reason_ + "，检查现场后重启任务节点";
          return;
        }
        if (active_) {
          response->success = false;
          response->message = "任务正在执行";
          return;
        }
        run_requested_ = true;
        response->success = true;
        response->message = "任务已排队";
      });

    autostart_ = get_parameter("autostart").as_bool();
    exit_after_run_ = get_parameter("exit_after_run").as_bool();
    if (autostart_) {
      run_requested_ = true;
    }
    RCLCPP_INFO(
      get_logger(), "多站巡检就绪：%zu 个站点，配置 %s",
      stations_.size(), stations_file_.c_str());
  }

  void start_if_requested()
  {
    if (!run_requested_ || active_) {
      return;
    }
    run_requested_ = false;
    if (stations_.empty()) {
      RCLCPP_ERROR(get_logger(), "没有可用站点，任务不启动");
      return;
    }
    const double sim_now = now().seconds();
    if (sim_now <= 0.0) {
      // The first /clock message may not have arrived yet when the node starts
      run_requested_ = true;
      return;
    }
    results_.clear();
    station_index_ = 0;
    phase_ = Phase::Idle;
    tree_ready_ = false;
    return_home_ok_ = false;
    started_sim_ = sim_now;
    active_ = true;
    tree_ = factory_.createTreeFromText(
      R"(<root main_tree_to_execute="Stow">
           <BehaviorTree ID="Stow">
             <Sequence>
               <WaitUntilStopped/>
               <RetractArm pose="{home_pose}" timeout="8.0" server_timeout="12000"
                           service_name="/arm/set_pose"/>
             </Sequence>
           </BehaviorTree>
         </root>)", common_blackboard());
    phase_ = Phase::InitialStow;
    tree_ready_ = true;
    RCLCPP_INFO(
      get_logger(), "开始多站巡检，共 %zu 个站点", stations_.size());
  }

  BT::NodeStatus tick()
  {
    if (!active_) {
      return BT::NodeStatus::RUNNING;
    }
    if (phase_ == Phase::Inspect) {
      if (inspect_future_.valid() &&
        inspect_future_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        auto response = inspect_future_.get();
        if (!response) {
          record_station_failure();
          return abort_parked("三视角巡检服务返回空响应，收臂未确认");
        } else {
          const bool success = record_station_response(response);
          if (!response->arm_stowed) {
            return abort_parked("三视角巡检结束，收臂未确认");
          }
          advance_station(success);
        }
      } else if (std::chrono::steady_clock::now() >= inspect_deadline_)
      {
        // Dropping the client request does not cancel an in-flight ROS service
        inspect_client_->remove_pending_request(inspect_request_id_);
        record_station_failure();
        return abort_parked("三视角巡检服务超时，收臂未确认");
      }
      return BT::NodeStatus::RUNNING;
    }
    if (!tree_ready_) {
      return BT::NodeStatus::RUNNING;
    }

    const BT::NodeStatus status = tree_.tickRoot();
    if (status == BT::NodeStatus::RUNNING) {
      return status;
    }

    tree_ready_ = false;
    if (phase_ == Phase::InitialStow) {
      if (status != BT::NodeStatus::SUCCESS) {
        return abort_parked("起步前未确认底盘停稳与机械臂收纳");
      }
      prepare_station(0);
      return BT::NodeStatus::RUNNING;
    }
    if (phase_ == Phase::Home) {
      return_home_ok_ = (status == BT::NodeStatus::SUCCESS);
      finish_mission();
      return status;
    }
    if (phase_ == Phase::Align || phase_ == Phase::ApproachAlign) {
      if (status != BT::NodeStatus::SUCCESS) {
        fail_alignment("转向未完成或未确认停稳");
      } else {
        prepare_align(station_index_, phase_ == Phase::ApproachAlign);
      }
      return BT::NodeStatus::RUNNING;
    }
    if (phase_ == Phase::Nav || phase_ == Phase::ApproachNav) {
      if (status == BT::NodeStatus::SUCCESS) {
        prepare_align(station_index_, phase_ == Phase::ApproachNav);
        return BT::NodeStatus::RUNNING;
      }
      RCLCPP_WARN(get_logger(), "站点 %s 导航失败", stations_[station_index_].name.c_str());
      record_station_failure();
      advance_station(false);
      return BT::NodeStatus::RUNNING;
    }
    return BT::NodeStatus::RUNNING;
  }

  bool active() const {return active_;}
  bool exit_after_run() const {return exit_after_run_;}

private:
  BT::Blackboard::Ptr common_blackboard()
  {
    auto blackboard = BT::Blackboard::create();
    blackboard->set("node", shared_from_this());
    blackboard->set("bt_loop_duration", std::chrono::milliseconds(10));
    blackboard->set("server_timeout", std::chrono::milliseconds(20000));
    blackboard->set("wait_for_service_timeout", std::chrono::milliseconds(5000));
    blackboard->set("home_pose", home_pose_);
    return blackboard;
  }

  void prepare_station(size_t index)
  {
    prepare_station_nav(index, stations_[index].approach_distance > 0.0);
  }

  void prepare_station_nav(size_t index, bool approach)
  {
    const StationConfig & station = stations_[index];
    const double offset = approach ? station.approach_distance : 0.0;
    const double x = station.x - offset * std::cos(station.yaw);
    const double y = station.y - offset * std::sin(station.yaw);
    align_attempts_ = 0;
    auto blackboard = common_blackboard();
    blackboard->set("station", station.name);
    blackboard->set("goal", make_pose(x, y, station.yaw));
    tree_ = factory_.createTreeFromText(
      station_nav_xml(station, nav_timeout_ms_), blackboard);
    phase_ = approach ? Phase::ApproachNav : Phase::Nav;
    tree_ready_ = true;
    RCLCPP_INFO(
      get_logger(), "站点 %zu/%zu：%s，%s (%.2f, %.2f, %.2f)，%zu 个视角",
      index + 1, stations_.size(), station.name.c_str(),
      approach ? "预对准点" : "停车", x, y, station.yaw, station.views.size());
  }

  void prepare_straight_approach(double distance)
  {
    if (distance <= 0.0) {
      fail_alignment("预对准点已超出直线进站范围");
      return;
    }
    auto blackboard = common_blackboard();
    blackboard->set("distance", distance);
    tree_ = factory_.createTreeFromText(
      R"(<root main_tree_to_execute="StraightApproach">
           <BehaviorTree ID="StraightApproach">
             <Sequence>
               <Timeout msec="25000">
                 <DriveOnHeading dist_to_travel="{distance}" speed="0.15" time_allowance="20"
                                 server_name="drive_on_heading"/>
               </Timeout>
               <WaitUntilStopped/>
             </Sequence>
           </BehaviorTree>
         </root>)", blackboard);
    align_attempts_ = 0;
    phase_ = Phase::Nav;
    tree_ready_ = true;
    RCLCPP_INFO(get_logger(), "直线进站 %.2f m", distance);
  }

  void prepare_align(size_t index, bool approach)
  {
    const StationConfig & station = stations_[index];
    if (!approach && !station.has_face_yaw) {
      prepare_inspect(index);
      return;
    }
    const auto base = current_base_pose();
    if (!base) {
      fail_alignment("缺少新鲜的停车位姿");
      return;
    }
    const double dx = station.x - base->x;
    const double dy = station.y - base->y;
    const double target = approach ? std::atan2(dy, dx) : station.face_yaw;
    const double delta = heading_error(target, base->yaw);
    const double tolerance = approach ? 0.055 : kHeadingTolerance;
    if (std::abs(delta) <= tolerance) {
      if (approach) {
        const double along_track = dx * std::cos(base->yaw) + dy * std::sin(base->yaw);
        prepare_straight_approach(along_track - station.approach_stop_margin);
      } else {
        prepare_inspect(index);
      }
      return;
    }
    if (align_attempts_ >= kMaxAlignAttempts) {
      RCLCPP_WARN(get_logger(), "停车朝向 %.2f，目标 %.2f，剩余偏差 %.2f rad",
        base->yaw, target, delta);
      fail_alignment("停车朝向未达到拍摄容差");
      return;
    }
    ++align_attempts_;
    auto blackboard = common_blackboard();
    tree_ = factory_.createTreeFromText(align_tree_xml(delta), blackboard);
    phase_ = approach ? Phase::ApproachAlign : Phase::Align;
    tree_ready_ = true;
    RCLCPP_INFO(
      get_logger(), "站点 %s 第 %d 次对准：底盘 yaw %.2f，目标 %.2f，原地转 %.2f rad",
      station.name.c_str(), align_attempts_, base->yaw, target, delta);
  }

  void prepare_inspect(size_t index)
  {
    const StationConfig & station = stations_[index];
    auto request = std::make_shared<InspectThreeViewsService::Request>();
    request->station = station.name;
    request->stow_pose = parse_pose(home_pose_);
    for (const auto & view : station.views) {
      request->view_names.push_back(view.name);
      for (double value : parse_pose(view.arm_pose)) {
        request->arm_poses.push_back(value);
      }
    }
    if (!inspect_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "三视角巡检服务不可用");
      record_station_failure();
      advance_station(false);
      return;
    }
    auto pending = inspect_client_->async_send_request(request);
    inspect_request_id_ = pending.request_id;
    inspect_future_ = pending.share();
    inspect_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(inspect_timeout_ms_);
    phase_ = Phase::Inspect;
    tree_ready_ = false;
    RCLCPP_INFO(
      get_logger(), "站点 %s 到站，调用三视角巡检（%zu 个视角）",
      station.name.c_str(), station.views.size());
  }

  static double heading_error(double target, double actual)
  {
    return std::atan2(std::sin(target - actual), std::cos(target - actual));
  }

  void fail_alignment(const char * reason)
  {
    RCLCPP_WARN(get_logger(), "站点 %s 跳过拍摄：%s",
      stations_[station_index_].name.c_str(), reason);
    record_station_failure();
    advance_station(false);
  }

  struct PlanarPose
  {
    double x;
    double y;
    double yaw;
  };

  std::optional<PlanarPose> current_base_pose()
  {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "map", "base_footprint", tf2::TimePointZero);
      if ((now() - rclcpp::Time(transform.header.stamp)).seconds() > 0.5) {
        return std::nullopt;
      }
      const auto & p = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      return PlanarPose{p.x, p.y, std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN(get_logger(), "读取 map->base_footprint 失败：%s", error.what());
      return std::nullopt;
    }
  }

  void advance_station(bool success)
  {
    if (!success && !continue_on_failure_) {
      RCLCPP_WARN(get_logger(), "站点失败且未开启 continue_on_failure，提前返航");
      station_index_ = stations_.size();
    }
    ++station_index_;
    if (station_index_ < stations_.size()) {
      prepare_station(station_index_);
    } else {
      prepare_home();
    }
  }

  void prepare_home()
  {
    auto blackboard = common_blackboard();
    blackboard->set(
      "home_goal",
      make_pose(
        get_parameter("home_x").as_double(),
        get_parameter("home_y").as_double(),
        get_parameter("home_yaw").as_double()));
    tree_ = factory_.createTreeFromText(home_tree_xml(), blackboard);
    phase_ = Phase::Home;
    tree_ready_ = true;
    RCLCPP_INFO(get_logger(), "全部站点结束，返航");
  }

  bool record_station_response(
    const std::shared_ptr<InspectThreeViewsService::Response> & response)
  {
    StationResult result;
    result.config = stations_[station_index_];
    size_t captured = 0;
    for (size_t view = 0; view < result.config.views.size(); ++view) {
      ViewResult view_result;
      view_result.name = result.config.views[view].name;
      if (view < response->captured.size()) {
        view_result.captured = response->captured[view];
      }
      if (view_result.captured) {
        if (view < response->image_paths.size()) {
          view_result.image = response->image_paths[view];
        }
        view_result.captured =
          !view_result.image.empty() && std::filesystem::exists(view_result.image);
        if (view < response->camera_poses.size()) {
          view_result.camera = response->camera_poses[view];
        }
      }
      if (view_result.captured) {
        ++captured;
      } else {
        RCLCPP_WARN(
          get_logger(), "站点 %s 缺少视角 %s",
          result.config.name.c_str(), view_result.name.c_str());
      }
      result.views.push_back(view_result);
    }
    result.completed = response->success && response->arm_stowed &&
      captured == result.views.size();
    results_.push_back(result);
    RCLCPP_INFO(
      get_logger(), "站点 %s：%zu/%zu 视角完成（%s）",
      result.config.name.c_str(), captured, result.config.views.size(),
      response->message.c_str());
    return result.completed;
  }

  void record_station_failure()
  {
    StationResult result;
    result.config = stations_[station_index_];
    result.completed = false;
    for (const auto & view : result.config.views) {
      ViewResult view_result;
      view_result.name = view.name;
      RCLCPP_WARN(
        get_logger(), "站点 %s 缺少视角 %s",
        result.config.name.c_str(), view.name.c_str());
      result.views.push_back(view_result);
    }
    results_.push_back(result);
  }

  void finish_mission()
  {
    active_ = false;
    phase_ = Phase::Idle;
    tree_ready_ = false;
    const double finished_sim = now().seconds();
    const std::filesystem::path manifest = write_manifest(finished_sim);

    size_t captured = 0;
    size_t expected = 0;
    size_t failed_stations = 0;
    for (const auto & station : results_) {
      if (!station.completed) {
        ++failed_stations;
      }
      for (const auto & view : station.views) {
        ++expected;
        if (view.captured) {
          ++captured;
        }
      }
    }
    RCLCPP_INFO(
      get_logger(), "多站巡检结束：%zu/%zu 个视角，%zu 个站点失败，返航%s，manifest %s",
      captured, expected, failed_stations, return_home_ok_ ? "成功" : "失败",
      manifest.string().c_str());
  }

  BT::NodeStatus abort_parked(const char * reason)
  {
    abort_reason_ = reason;
    RCLCPP_ERROR(get_logger(), "巡检中止，底盘留在现场：%s", reason);
    finish_mission();
    return BT::NodeStatus::FAILURE;
  }

  std::filesystem::path write_manifest(double finished_sim)
  {
    std::filesystem::create_directories(records_dir_);
    const auto wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    std::ostringstream name;
    name << "manifest_" << wall_ms << ".yaml";
    const std::filesystem::path path = records_dir_ / name.str();
    std::ofstream out(path);
    out << std::fixed << std::setprecision(4);
    out << "manifest_version: 1\n"
        << "started_sim: " << started_sim_ << "\n"
        << "finished_sim: " << finished_sim << "\n"
        << "stations_file: " << yaml_quote(stations_file_) << "\n"
        << "return_home: " << (return_home_ok_ ? "true" : "false") << "\n";
    if (!abort_reason_.empty()) {
      out << "abort_reason: " << yaml_quote(abort_reason_) << "\n";
    }
    out << (results_.empty() ? "stations: []\n" : "stations:\n");
    for (const auto & station : results_) {
      out << "  - name: " << yaml_quote(station.config.name) << "\n"
          << "    goal: [" << station.config.x << ", " << station.config.y
          << ", " << station.config.yaw << "]\n"
          << "    status: " << (station.completed ? "completed" : "failed") << "\n"
          << "    views:\n";
      for (const auto & view : station.views) {
        out << "      - name: " << yaml_quote(view.name) << "\n"
            << "        status: " << (view.captured ? "captured" : "missing") << "\n";
        if (view.captured) {
          const auto & position = view.camera.pose.position;
          const auto & orientation = view.camera.pose.orientation;
          out << "        image: " << yaml_quote(view.image) << "\n"
              << "        camera:\n"
              << "          frame_id: " << yaml_quote(view.camera.header.frame_id) << "\n"
              << "          position: [" << position.x << ", " << position.y
              << ", " << position.z << "]\n"
              << "          orientation: [" << orientation.x << ", " << orientation.y
              << ", " << orientation.z << ", " << orientation.w << "]\n";
        }
      }
    }

    out << "missing_views:\n";
    bool any_missing = false;
    for (const auto & station : results_) {
      for (const auto & view : station.views) {
        if (!view.captured) {
          any_missing = true;
          out << "  - " << yaml_quote(station.config.name + "/" + view.name) << "\n";
        }
      }
    }
    if (!any_missing) {
      out << "  []\n";
    }
    return path;
  }

  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  rclcpp::Service<Trigger>::SharedPtr run_service_;
  rclcpp::Client<InspectThreeViewsService>::SharedPtr inspect_client_;
  std::shared_future<std::shared_ptr<InspectThreeViewsService::Response>> inspect_future_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<StationConfig> stations_;
  std::vector<StationResult> results_;
  std::string stations_file_;
  std::string home_pose_;
  std::string abort_reason_;
  std::filesystem::path records_dir_;
  double started_sim_ = 0.0;
  std::chrono::steady_clock::time_point inspect_deadline_;
  int64_t inspect_request_id_ = 0;
  size_t station_index_ = 0;
  enum class Phase {Idle, InitialStow, ApproachNav, ApproachAlign, Nav, Align, Inspect, Home};
  Phase phase_ = Phase::Idle;
  bool run_requested_ = false;
  bool active_ = false;
  bool autostart_ = false;
  bool exit_after_run_ = false;
  bool continue_on_failure_ = true;
  int nav_timeout_ms_ = 120000;
  int inspect_timeout_ms_ = 90000;
  bool tree_ready_ = false;
  bool return_home_ok_ = false;
  static constexpr double kHeadingTolerance = 0.12;
  static constexpr int kMaxAlignAttempts = 3;
  int align_attempts_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionNode>();
  try {
    node->initialize();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(node->get_logger(), "任务初始化失败：%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok()) {
    executor.spin_some(std::chrono::milliseconds(10));
    node->start_if_requested();
    if (node->active()) {
      const BT::NodeStatus status = node->tick();
      if (status == BT::NodeStatus::RUNNING) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      } else if (node->exit_after_run()) {
        break;
      }
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  rclcpp::shutdown();
  return 0;
}
