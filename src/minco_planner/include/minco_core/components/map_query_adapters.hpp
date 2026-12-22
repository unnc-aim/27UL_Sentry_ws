#ifndef MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
#define MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_

#include "minco_core/header.hpp"

#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

namespace minco_planner {

class Nav2CostmapQuery : public rog_map::MapQueryInterface
{
public:
  explicit Nav2CostmapQuery(nav2_costmap_2d::Costmap2D * costmap);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  struct EdtSnapshot
  {
    int width{0};
    int height{0};
    double origin_x{0.0};
    double origin_y{0.0};
    double resolution{0.05};
    std::vector<float> dists;
    std::chrono::steady_clock::time_point built_at{};
  };

  std::shared_ptr<const EdtSnapshot> getOrBuildEdt() const;
  static double sampleEdt(const EdtSnapshot & edt, double wx, double wy);

  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  mutable std::mutex edt_mtx_;
  mutable std::shared_ptr<const EdtSnapshot> edt_snapshot_;
};

class FrameAwareRogQuery : public rog_map::MapQueryInterface
{
public:
  FrameAwareRogQuery(std::shared_ptr<rog_map::MapQueryInterface> raw,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::string planning_frame,
    std::string rog_frame,
    rclcpp::Clock::SharedPtr clock,
    rclcpp::Logger logger);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  bool transformPlanningToRog(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool transformRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool rotateRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;

  std::shared_ptr<rog_map::MapQueryInterface> raw_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string planning_frame_;
  std::string rog_frame_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
};

class FusedPriorAndRogQuery : public rog_map::MapQueryInterface
{
public:
  FusedPriorAndRogQuery(std::shared_ptr<rog_map::MapQueryInterface> rog_query,
    std::shared_ptr<rog_map::MapQueryInterface> prior_query);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  std::shared_ptr<rog_map::MapQueryInterface> rog_;
  std::shared_ptr<rog_map::MapQueryInterface> prior_;
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
