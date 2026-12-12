#pragma once

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "inspection_interfaces/action/run_step.hpp"
#include "yaml-cpp/yaml.h"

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
  std::string message;
  std::vector<ViewResult> views;
};

class RunPlan
{
  using Step = inspection_interfaces::action::RunStep;
  using Path = std::filesystem::path;

public:
  std::string id;
  Path directory;
  std::vector<StationConfig> stations;
  std::string next = "prepare";
  size_t index = 0;

  bool valid(const Step::Goal & goal, const std::vector<StationConfig> & available) const
  {
    if (goal.step != next) {return false;}
    if (goal.step == "prepare") {
      if (!goal.run_id.empty() || !goal.station.empty() || goal.stations.empty()) {return false;}
      std::set<std::string> seen;
      for (const auto & name : goal.stations) {
        if (!seen.insert(name).second ||
          std::none_of(available.begin(), available.end(), [&](const auto & station) {
            return station.name == name;
          })) {return false;}
      }
      return true;
    }
    if (!goal.stations.empty() || goal.run_id != id || id.empty()) {return false;}
    if (goal.step == "dock" || goal.step == "inspect") {
      return index < stations.size() && goal.station == stations[index].name;
    }
    return goal.station.empty() && (goal.step == "home" || goal.step == "finish");
  }

  void begin(
    const std::string & uuid, const Path & root, const Step::Goal & goal,
    const std::vector<StationConfig> & available)
  {
    id = uuid;
    directory = std::filesystem::absolute(root) / id;
    stations.clear();
    for (const auto & name : goal.stations) {
      stations.push_back(*std::find_if(available.begin(), available.end(),
          [&](const auto & station) {return station.name == name;}));
    }
    index = 0;
    if (!std::filesystem::create_directories(directory)) {
      throw std::runtime_error("轮次目录已存在");
    }
  }

  void advance()
  {
    if (next == "prepare") {next = "dock";}
    else if (next == "dock") {next = "inspect";}
    else if (next == "inspect") {next = ++index == stations.size() ? "home" : "dock";}
    else if (next == "home") {next = "finish";}
    else {next = "prepare";}
  }

  // Always account against the original plan, including stations not visited
  void summarize(
    const std::vector<StationResult> & results, const std::string & attempted,
    bool returned, double started, double finished, bool persist, Step::Result & out) const
  {
    YAML::Node doc;
    doc["manifest_version"] = 2;
    doc["run_id"] = id;
    doc["started_sim"] = started;
    doc["finished_sim"] = finished;
    doc["return_home"] = returned;
    doc["stopped"] = out.stopped;
    doc["arm_stowed"] = out.arm_stowed;
    if (!out.success) {doc["abort_reason"] = out.message;}
    doc["missing_views"] = YAML::Node(YAML::NodeType::Sequence);
    out.captured_count = 0;
    out.complete = !stations.empty();
    for (const auto & station : stations) {
      auto saved = std::find_if(results.begin(), results.end(), [&](const auto & entry) {
          return entry.config.name == station.name;
        });
      const bool visited = saved != results.end();
      const bool attempted_station = visited || attempted == station.name;
      bool complete = visited && saved->completed;
      YAML::Node row;
      row["name"] = station.name;
      row["goal"] = std::vector<double>{station.x, station.y, station.yaw};
      for (size_t i = 0; i < station.views.size(); ++i) {
        YAML::Node view;
        const auto & name = station.views[i].name;
        view["name"] = name;
        if (visited && i < saved->views.size() &&
          verified_view(station.name, name, saved->views[i], view))
        {
          view["status"] = "captured";
          ++out.captured_count;
        } else {
          complete = false;
          view["status"] = attempted_station ? "missing" : "not_executed";
          doc["missing_views"].push_back(station.name + "/" + name);
        }
        row["views"].push_back(view);
      }
      row["status"] = complete ? "completed" : attempted_station ? "failed" : "not_executed";
      row["message"] = visited ? saved->message : attempted_station ? out.message : "未执行";
      if (visited && saved->completed && !complete) {
        row["message"] = "原始图像或同轮拍摄元数据缺失";
      }
      doc["stations"].push_back(row);
      out.complete = out.complete && complete;
    }
    if (!persist) {return;}
    if (out.success) {
      out.message = out.complete ? "已返航，计划视角全部核实" : "已返航，部分视角缺失或未核实";
    }
    doc["message"] = out.message;
    doc["captured_count"] = out.captured_count;
    doc["complete"] = out.complete;
    const Path path = directory / "manifest.yaml";
    const Path pending = directory / "manifest.tmp";
    std::ofstream stream;
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream.open(pending);
    stream << doc << '\n';
    stream.close();
    std::filesystem::rename(pending, path);
    out.manifest = path.string();
  }

private:
  bool verified_view(
    const std::string & station, const std::string & name,
    const ViewResult & view, YAML::Node & data) const
  {
    if (!view.captured || view.name != name || view.image.empty()) {return false;}
    try {
      const Path path = std::filesystem::canonical(view.image);
      Path meta = path;
      meta.replace_extension(".yaml");
      if (path.parent_path() != std::filesystem::canonical(directory) / station ||
        path.extension() != ".png" || !std::filesystem::is_regular_file(path) ||
        std::filesystem::file_size(path) == 0 || std::filesystem::is_symlink(meta))
      {
        return false;
      }
      const auto y = YAML::LoadFile(meta.string());
      if (y["run_id"].as<std::string>() != id || y["station"].as<std::string>() != station ||
        y["view"].as<std::string>() != name || y["image"].as<std::string>() != path.filename() ||
        y["frame_id"].as<std::string>() != "sim_world" || y["joints"].size() != 6 ||
        y["position"].size() != 3 || y["orientation"].size() != 4 ||
        !std::isfinite(y["sim_time"].as<double>())) {return false;}
      for (const auto & key : {"joints", "position", "orientation"}) {
        for (const auto & item : y[key]) {
          if (!std::isfinite(item.as<double>())) {return false;}
        }
      }
      data["image"] = (Path(station) / path.filename()).string();
      data["sim_time"] = y["sim_time"];
      data["joints"] = y["joints"];
      for (const auto & key : {"frame_id", "position", "orientation"}) {
        data["camera"][key] = y[key];
      }
      return true;
    } catch (const std::exception &) {
      return false;
    }
  }
};
