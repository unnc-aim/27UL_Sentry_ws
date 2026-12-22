#include "minco_core/components/trajectory_safety_checker.hpp"

#include "data_structure/base/trajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace minco_planner {

void TrajectorySafetyChecker::configure(
  double safe_dist, double sample_dt, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
{
  safe_dist_ = safe_dist;
  sample_dt_ = sample_dt > 1e-6 ? sample_dt : 0.05;
  clock_ = std::move(clock);
  logger_ = logger;
}

void TrajectorySafetyChecker::setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query)
{
  dynamic_query_ = std::move(dynamic_query);
}

bool TrajectorySafetyChecker::ensureQueryAvailable() const
{
  if (dynamic_query_) {
    return true;
  }
  RCLCPP_ERROR_THROTTLE(logger_,
    *clock_,
    1000,
    "[MincoPlanner] ROGMap dynamic query is unavailable for trajectory safety check.");
  return false;
}

bool TrajectorySafetyChecker::checkPoint(const Eigen::Vector3d & pos) const
{
  // 安全检查先拒绝二维 layer 中的致命/膨胀代价值，再用 ROGMap distance field 与 safe_dist_ 比较。
  // ROGMap field 已扣除 field.inflation_radius，safe_dist_ 会继续增加规划安全余量。
  if (!ensureQueryAvailable()) {
    return false;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (dynamic_query_->worldToMap(pos.x(), pos.y(), mx, my)) {
    const unsigned char cost = dynamic_query_->value(mx, my);
    if (cost == nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      return false;
    }
  }
  double esdf_dist = 0.0;
  Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  if (!query.ok) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      1000,
      "[MincoPlanner] Trajectory safety query failed: %s",
      rog_map::queryStatusName(query.status));
    return false;
  }
  esdf_dist = query.distance;
  esdf_grad = query.gradient;
  (void)esdf_grad;
  return std::isfinite(esdf_dist) && esdf_dist > safe_dist_;
}

bool TrajectorySafetyChecker::checkTrajectory(const traj_opt::Trajectory & traj) const
{
  return evaluateTrajectory(traj, 0.0, 0.0, 0.17).safe;
}

TrajectorySafetyReport TrajectorySafetyChecker::evaluateTrajectory(
  const traj_opt::Trajectory & traj,
  double start_time_offset,
  double urgent_horizon_s,
  double hard_collision_dist) const
{
  TrajectorySafetyReport report;
  report.safe = false;
  report.urgent_collision = true;

  if (!ensureQueryAvailable() || traj.empty()) {
    return report;
  }

  const double dur = traj.getTotalDuration();
  report.duration = dur;
  if (!std::isfinite(dur) || dur <= 1e-9) {
    return report;
  }

  const double resolution = dynamic_query_->resolution();
  const double max_velocity = traj.getMaxVelRate();
  if (!std::isfinite(resolution) || resolution <= 1e-6 ||
      !std::isfinite(max_velocity) || max_velocity < 0.0) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[MincoPlanner] Safety early-return: res=%.3f max_v=%.3f dur=%.3f", resolution, max_velocity, dur);
    return report;
  }

  const double t_start = std::clamp(
    std::isfinite(start_time_offset) ? start_time_offset : 0.0, 0.0, dur);
  const double remain = dur - t_start;
  if (remain <= 1e-6) {
    const Eigen::Vector3d end_pt = traj.getPos(dur);
    const bool end_ok = checkPoint(end_pt);
    report.safe = end_ok;
    report.urgent_collision = false;
    report.violation_lead_time = 0.0;
    report.violation_time = dur;
    report.min_distance = getDistance(end_pt);
    report.violation_pos = end_pt;
    return report;
  }

  const double spatial_dt = max_velocity > 1e-6 ? resolution / max_velocity : sample_dt_;
  const double effective_dt = std::min(sample_dt_, spatial_dt);
  if (!std::isfinite(effective_dt) || effective_dt <= 0.0) {
    return report;
  }

  const double required_intervals = std::ceil(remain / effective_dt);
  if (!std::isfinite(required_intervals) ||
      required_intervals > static_cast<double>(std::numeric_limits<int>::max())) {
    return report;
  }
  const int interval_count = std::max(1, static_cast<int>(required_intervals));
  const bool two_tier = urgent_horizon_s > 1e-6;
  const double hard_horizon_s = urgent_horizon_s + 0.25;

  // If trajectory starts while grazing near a wall/obstacle (d0 < safe_dist_), allow
  // the initial departure segment as long as clearance is non-decreasing and outside hard core.
  const double d0 = getDistance(traj.getPos(t_start));
  const bool start_grazing = std::isfinite(d0) && d0 <= safe_dist_;
  const double depart_window = std::min(0.45, 0.5 * remain);
  bool departed_safe = !start_grazing;

  bool found_soft_violation = false;
  TrajectorySafetyReport soft_report;
  soft_report.safe = false;
  soft_report.urgent_collision = false;
  soft_report.duration = dur;

  for (int i = 0; i <= interval_count; ++i) {
    const double dt_ahead = remain * static_cast<double>(i) / static_cast<double>(interval_count);
    const double t = t_start + dt_ahead;
    const Eigen::Vector3d pt = traj.getPos(t);
    if (checkPoint(pt)) {
      departed_safe = true;
      continue;
    }
    const double di = getDistance(pt);
    if (start_grazing && !departed_safe && dt_ahead <= depart_window) {
      if (std::isfinite(di) && di >= std::max(0.08, d0 - 0.03)) {
        continue;
      }
    }

    if (!two_tier) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 1000,
        "[MincoPlanner] Safety check failed at t=%.2f/%.2fs pos=(%.2f,%.2f) d=%.3fm (d0=%.3fm, min=%.2fm)",
        t, dur, pt.x(), pt.y(), di, d0, safe_dist_);
      report.safe = false;
      report.urgent_collision = true;
      report.violation_lead_time = dt_ahead;
      report.violation_time = t;
      report.min_distance = di;
      report.violation_pos = pt;
      return report;
    }

    const bool deep_or_invalid = (!std::isfinite(di) || di <= hard_collision_dist);
    const bool is_urgent =
      (dt_ahead <= urgent_horizon_s) || (deep_or_invalid && dt_ahead <= hard_horizon_s);
    if (is_urgent) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 1000,
        "[MincoPlanner] Urgent safety violation at dt=%.2fs (t=%.2f/%.2fs) pos=(%.2f,%.2f) "
        "d=%.3fm (d0=%.3fm, min=%.2fm, horizon=%.2fs)",
        dt_ahead, t, dur, pt.x(), pt.y(), di, d0, safe_dist_, urgent_horizon_s);
      report.safe = false;
      report.urgent_collision = true;
      report.violation_lead_time = dt_ahead;
      report.violation_time = t;
      report.min_distance = di;
      report.violation_pos = pt;
      return report;
    }

    if (!found_soft_violation) {
      found_soft_violation = true;
      soft_report.violation_lead_time = dt_ahead;
      soft_report.violation_time = t;
      soft_report.min_distance = di;
      soft_report.violation_pos = pt;
    }
    // Past hard_horizon_s no subsequent sample can escalate to urgent.
    if (dt_ahead > hard_horizon_s) {
      break;
    }
  }

  if (found_soft_violation) {
    return soft_report;
  }

  if (!departed_safe) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[MincoPlanner] Safety failed: never departed safe (remain=%.2f d0=%.3f min=%.2f)",
      remain, d0, safe_dist_);
    report.safe = false;
    report.urgent_collision = !two_tier || (!std::isfinite(d0) || d0 <= hard_collision_dist);
    report.violation_lead_time = 0.0;
    report.violation_time = t_start;
    report.min_distance = d0;
    report.violation_pos = traj.getPos(t_start);
    return report;
  }

  report.safe = true;
  report.urgent_collision = false;
  report.min_distance = d0;
  return report;
}

double TrajectorySafetyChecker::getDistance(const Eigen::Vector3d & pos) const
{
  if (!dynamic_query_) {
    return 0.0;
  }
  double dist = 0.0;
  Eigen::Vector3d grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  dist = query.distance;
  grad = query.gradient;
  (void)grad;
  return query.ok ? dist : std::numeric_limits<double>::quiet_NaN();
}

bool TrajectorySafetyChecker::projectOutOfObstacle(Eigen::Vector3d & pos, double margin) const
{
  if (!dynamic_query_) {
    return false;
  }
  double esdf_dist = 0.0;
  Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  if (!query.ok) {
    return false;
  }
  esdf_dist = query.distance;
  esdf_grad = query.gradient;
  const double target_clear = safe_dist_ + margin;
  if (esdf_dist < target_clear && esdf_grad.norm() > 1e-6) {
    const double push = std::min(0.45, target_clear - esdf_dist);
    pos += push * esdf_grad.normalized();
    return true;
  }
  return false;
}

}  // namespace minco_planner
