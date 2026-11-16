#include "kr3_apps/process_path.hpp"

#include <utility>
#include <chrono>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <yaml-cpp/yaml.h>

namespace kr3_apps
{

using kr3_pick_place::MotionError;

ProcessPath::ProcessPath(rclcpp::Node::SharedPtr node, kr3_pick_place::Motion & motion,
                         TaskRecorder & rec, ProcessParams params)
: node_(std::move(node)), motion_(motion), rec_(rec), p_(std::move(params))
{
  io_pub_ = node_->create_publisher<std_msgs::msg::Bool>(p_.io_topic, rclcpp::QoS(10).reliable());
  rclcpp::QoS latched(1);
  latched.transient_local();
  bead_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(p_.marker_topic, latched);
  t0_ = node_->now();
  set_io(false);
}

void ProcessPath::set_io(bool on)
{
  std_msgs::msg::Bool m;
  m.data = on;
  io_pub_->publish(m);
  IoEvent e{(node_->now() - t0_).seconds(), on, rec_.tcp_xyz().value_or(Vec3::Constant(NAN))};
  current_io_.push_back(e);
}

Eigen::Quaterniond ProcessPath::orientation_for(const Seam & s) const
{
  // Arcs keep one constant orientation (Pilz CIRC holds orientation); the travel angle is
  // applied along the chord, the work angle about it.
  const Vec3 dir = s.type == Seam::Type::Line ? seam_direction(s) : (s.end - s.start).normalized();
  return torch_orientation(dir, p_.work_angle_deg, s.type == Seam::Type::Line ? p_.travel_angle_deg : 0.0);
}

void ProcessPath::publish_bead(const std::string & id, const std::vector<Vec3> & pts)
{
  if (pts.size() < 2) return;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "world";
  m.header.stamp = node_->now();
  m.ns = p_.name + "_bead";
  m.id = marker_id_++;
  m.type = visualization_msgs::msg::Marker::LINE_STRIP;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = p_.bead_width;
  m.color.r = p_.bead_rgba[0];
  m.color.g = p_.bead_rgba[1];
  m.color.b = p_.bead_rgba[2];
  m.color.a = p_.bead_rgba[3];
  m.text = id;
  for (const auto & v : pts) {
    geometry_msgs::msg::Point p;
    p.x = v.x();
    p.y = v.y();
    p.z = v.z() - p_.standoff + p_.bead_width * 0.25;  // bead sits on the surface
    m.points.push_back(p);
  }
  beads_.markers.push_back(m);
  bead_pub_->publish(beads_);
}

PathResult ProcessPath::run(const std::string & id, const std::vector<Seam> & segments)
{
  PathResult res;
  res.id = id;
  if (segments.empty()) {
    res.failed_step = "plan";
    res.detail = "no segments";
    return res;
  }
  current_io_.clear();
  const std::string tag = p_.name + ":" + id;
  const Seam & first = segments.front();
  const Seam & last = segments.back();
  const Eigen::Quaterniond q0 = orientation_for(first);
  const Vec3 approach = up(first.start) + Vec3(0, 0, p_.approach_height);
  const double scale = std::clamp(p_.travel_speed / p_.cartesian_max_vel, 1e-4, 1.0);

  // nominal (or weave) reference of the whole path, offset by the standoff
  std::vector<std::vector<Vec3>> segment_paths;
  std::vector<Vec3> reference;
  for (const auto & s : segments) {
    std::vector<Vec3> pts = (s.type == Seam::Type::Line && s.weave_amplitude > 0.0)
      ? weave_path(s, p_.travel_speed, p_.weave_points_per_period) : sample_seam(s);
    for (auto & v : pts) v = up(v);
    segment_paths.push_back(pts);
    reference.insert(reference.end(), pts.begin(), pts.end());
    res.length_m += polyline_length(pts);
  }

  auto step = [&](const std::string & name, auto && fn) -> bool {
      bool ok = false;
      try {
        ok = fn();
      } catch (const MotionError & e) {
        res.detail = e.what();
      }
      if (!ok && res.failed_step.empty()) res.failed_step = name;
      return ok;
    };
  auto finish_off = [&] {
      motion_.set_speed_override(std::nullopt);
      set_io(false);
      rec_.idle();
    };

  rec_.set_step(tag + ":approach", approach, q0);
  if (!step("approach", [&] {return motion_.ptp(approach, q0).ok;})) {finish_off(); res.io = current_io_; return res;}
  rec_.set_step(tag + ":touch", up(first.start), q0);
  motion_.set_speed_override(p_.approach_scaling);
  const bool touched = step("touch", [&] {return motion_.lin(up(first.start), q0).ok;});
  motion_.set_speed_override(std::nullopt);
  if (!touched) {finish_off(); res.io = current_io_; return res;}

  const std::string process_step = tag + ":process";
  rec_.set_step(process_step, up(first.start), q0, reference);
  set_io(true);
  const auto t_on = std::chrono::steady_clock::now();
  node_->get_clock()->sleep_for(rclcpp::Duration::from_seconds(p_.ignition_delay_s));  // process dwell: node clock
  motion_.set_speed_override(scale);
  bool ok = true;
  for (size_t i = 0; i < segments.size() && ok; ++i) {
    const Seam & s = segments[i];
    const auto q = orientation_for(s);
    if (s.type == Seam::Type::Arc) {
      ok = step("process", [&] {return motion_.circ(up(s.end), up(s.mid), q).ok;});
    } else if (s.weave_amplitude > 0.0) {
      const auto & pts = segment_paths[i];
      for (size_t k = 1; k < pts.size() && ok; ++k) {
        ok = step("process", [&] {return motion_.lin(pts[k], q).ok;});
      }
    } else {
      ok = step("process", [&] {return motion_.lin(up(s.end), q).ok;});
    }
  }
  motion_.set_speed_override(std::nullopt);
  if (ok) node_->get_clock()->sleep_for(rclcpp::Duration::from_seconds(p_.crater_fill_s));
  std::this_thread::sleep_for(std::chrono::milliseconds(60));  // let the recorder catch the end
  set_io(false);
  res.process_time_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_on).count();

  const auto achieved = rec_.samples_of(process_step);
  const auto dev = rec_.deviations_of(process_step);
  res.deviation = path_stats(dev);
  res.samples = dev.size();
  const double motion_time = res.process_time_s - p_.ignition_delay_s - p_.crater_fill_s;
  res.mean_speed_mps = motion_time > 0 ? polyline_length(achieved) / motion_time : 0.0;
  publish_bead(id, achieved);

  const Eigen::Quaterniond q_end = orientation_for(last);
  const Vec3 retreat = up(last.end) + Vec3(0, 0, p_.approach_height);
  rec_.set_step(tag + ":retreat", retreat, q_end);
  motion_.set_speed_override(p_.approach_scaling);
  if (ok) ok = step("retreat", [&] {return motion_.lin(retreat, q_end).ok;});
  motion_.set_speed_override(std::nullopt);
  rec_.idle();
  res.io = current_io_;
  res.ok = ok;
  return res;
}

std::string ProcessPath::json(const std::vector<PathResult> & results) const
{
  std::ostringstream o;
  o << "[";
  for (size_t i = 0; i < results.size(); ++i) {
    const auto & r = results[i];
    o << (i ? "," : "") << "\n    {\"id\": " << json_str(r.id) << ", \"ok\": " << (r.ok ? "true" : "false")
      << ", \"failed_step\": " << json_str(r.failed_step) << ", \"length_m\": " << json_num(r.length_m)
      << ", \"process_time_s\": " << json_num(r.process_time_s) << ", \"mean_speed_mps\": "
      << json_num(r.mean_speed_mps) << ", \"deviation\": " << json_stats(r.deviation)
      << ", \"io_events\": " << r.io.size() << "}";
  }
  o << "\n  ]";
  return o.str();
}

namespace
{
Vec3 vec3(const YAML::Node & n, const std::string & what)
{
  if (!n || !n.IsSequence() || n.size() != 3) throw std::runtime_error(what + ": need [x, y, z]");
  return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};
}
}  // namespace

ProcessJob load_job(const std::string & path, ProcessParams defaults)
{
  YAML::Node root = YAML::LoadFile(path);
  ProcessJob job;
  job.params = std::move(defaults);
  auto & p = job.params;
  if (auto pr = root["process"]) {
    auto get = [&](const char * k, double & v) {if (pr[k]) v = pr[k].as<double>();};
    get("travel_speed", p.travel_speed);
    get("cartesian_max_vel", p.cartesian_max_vel);
    get("approach_height", p.approach_height);
    get("approach_scaling", p.approach_scaling);
    get("standoff", p.standoff);
    get("work_angle_deg", p.work_angle_deg);
    get("travel_angle_deg", p.travel_angle_deg);
    get("ignition_delay_s", p.ignition_delay_s);
    get("crater_fill_s", p.crater_fill_s);
    get("bead_width", p.bead_width);
    if (pr["io_topic"]) p.io_topic = pr["io_topic"].as<std::string>();
    if (pr["marker_topic"]) p.marker_topic = pr["marker_topic"].as<std::string>();
    if (pr["bead_rgba"] && pr["bead_rgba"].size() == 4) {
      for (int i = 0; i < 4; ++i) p.bead_rgba[i] = pr["bead_rgba"][i].as<float>();
    }
  }
  if (p.travel_speed <= 0.0 || p.travel_speed > p.cartesian_max_vel) {
    throw std::runtime_error("travel_speed must be in (0, cartesian_max_vel]");
  }
  for (const auto & pn : root["paths"]) {
    const auto id = pn["id"].as<std::string>();
    std::vector<Seam> segs;
    for (const auto & sn : pn["segments"]) {
      Seam s;
      s.id = id;
      const auto type = sn["type"].as<std::string>();
      s.start = vec3(sn["start"], id + ".start");
      s.end = vec3(sn["end"], id + ".end");
      if (type == "arc") {
        s.type = Seam::Type::Arc;
        s.mid = vec3(sn["mid"], id + ".mid");
        if (!circle_from_points(s.start, s.mid, s.end)) throw std::runtime_error(id + ": arc points are collinear");
      } else if (type == "line") {
        s.type = Seam::Type::Line;
        if (auto w = sn["weave"]) {
          s.weave_amplitude = w["amplitude"].as<double>(0.0);
          s.weave_frequency = w["frequency"].as<double>(0.0);
        }
      } else {
        throw std::runtime_error(id + ": unknown segment type '" + type + "'");
      }
      segs.push_back(s);
    }
    if (segs.empty()) throw std::runtime_error(id + ": no segments");
    job.paths.emplace_back(id, segs);
  }
  if (job.paths.empty()) throw std::runtime_error("job has no paths");
  return job;
}

}  // namespace kr3_apps
