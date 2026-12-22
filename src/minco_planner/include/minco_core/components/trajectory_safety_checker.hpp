#ifndef MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
#define MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_

#include "minco_core/header.hpp"

namespace minco_planner {

struct TrajectorySafetyReport
{
  bool safe{true};
  bool urgent_collision{false};
  double violation_lead_time{std::numeric_limits<double>::infinity()};
  double violation_time{std::numeric_limits<double>::infinity()};
  double min_distance{std::numeric_limits<double>::infinity()};
  double duration{0.0};
  Eigen::Vector3d violation_pos{Eigen::Vector3d::Zero()};
};

class TrajectorySafetyChecker
{
public:
  void configure(
    double safe_dist, double sample_dt, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger);
  void setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query);

  bool checkPoint(const Eigen::Vector3d & pos) const;
  bool checkTrajectory(const traj_opt::Trajectory & traj) const;
  TrajectorySafetyReport evaluateTrajectory(
    const traj_opt::Trajectory & traj,
    double start_time_offset = 0.0,
    double urgent_horizon_s = 0.0,
    double hard_collision_dist = 0.17) const;
  double getDistance(const Eigen::Vector3d & pos) const;
  bool projectOutOfObstacle(Eigen::Vector3d & pos, double margin) const;

private:
  bool ensureQueryAvailable() const;

  std::shared_ptr<rog_map::MapQueryInterface> dynamic_query_;
  double safe_dist_{0.0};
  double sample_dt_{0.05};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("TrajectorySafetyChecker")};
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
