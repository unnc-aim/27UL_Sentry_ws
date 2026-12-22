#include "minco_core/components/map_query_adapters.hpp"

#include "tf2/time.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>

namespace minco_planner {

namespace {

Eigen::Vector3d transformPoint(const geometry_msgs::msg::TransformStamped & tf, const Eigen::Vector3d & p)
{
  const auto & q_msg = tf.transform.rotation;
  const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  const Eigen::Vector3d t(
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
  return q * p + t;
}

Eigen::Vector3d rotateVector(const geometry_msgs::msg::TransformStamped & tf, const Eigen::Vector3d & v)
{
  const auto & q_msg = tf.transform.rotation;
  const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  return q * v;
}

bool isLethalCost(const unsigned char cost)
{
  return cost == nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

void edt1D(const std::vector<double> & input, int n, std::vector<double> & output,
  std::vector<int> & sites, std::vector<double> & edges)
{
  int k = 0;
  sites[0] = 0;
  edges[0] = -std::numeric_limits<double>::infinity();
  edges[1] = std::numeric_limits<double>::infinity();
  for (int i = 1; i < n; ++i) {
    const auto intersect = [&](int site) {
      return (input[i] + static_cast<double>(i) * i - input[site] - static_cast<double>(site) * site) /
             (2.0 * (i - site));
    };
    double s = intersect(sites[k]);
    while (s <= edges[k]) {
      s = intersect(sites[--k]);
    }
    sites[++k] = i;
    edges[k] = s;
    edges[k + 1] = std::numeric_limits<double>::infinity();
  }
  k = 0;
  for (int i = 0; i < n; ++i) {
    while (edges[k + 1] < i) {
      ++k;
    }
    const double d = static_cast<double>(i - sites[k]);
    output[i] = d * d + input[sites[k]];
  }
}

}  // namespace

Nav2CostmapQuery::Nav2CostmapQuery(nav2_costmap_2d::Costmap2D * costmap) : costmap_(costmap)
{
}

bool Nav2CostmapQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  return costmap_ && costmap_->worldToMap(wx, wy, mx, my);
}

void Nav2CostmapQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  if (!costmap_) {
    wx = 0.0;
    wy = 0.0;
    return;
  }
  costmap_->mapToWorld(mx, my, wx, wy);
}

unsigned int Nav2CostmapQuery::sizeX() const
{
  return costmap_ ? costmap_->getSizeInCellsX() : 0U;
}
unsigned int Nav2CostmapQuery::sizeY() const
{
  return costmap_ ? costmap_->getSizeInCellsY() : 0U;
}
double Nav2CostmapQuery::resolution() const
{
  return costmap_ ? costmap_->getResolution() : 0.0;
}
double Nav2CostmapQuery::originX() const
{
  return costmap_ ? costmap_->getOriginX() : 0.0;
}
double Nav2CostmapQuery::originY() const
{
  return costmap_ ? costmap_->getOriginY() : 0.0;
}

uint8_t Nav2CostmapQuery::value(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return costmap_->getCost(mx, my);
}

const unsigned char * Nav2CostmapQuery::values() const
{
  return costmap_ ? costmap_->getCharMap() : nullptr;
}

bool Nav2CostmapQuery::copyValues(std::vector<unsigned char> & out) const
{
  const auto * data = values();
  const size_t count = static_cast<size_t>(sizeX()) * static_cast<size_t>(sizeY());
  if (!data || count == 0U) {
    out.clear();
    return false;
  }
  out.assign(data, data + count);
  return true;
}

bool Nav2CostmapQuery::isValid(unsigned int mx, unsigned int my) const
{
  return costmap_ && mx < sizeX() && my < sizeY();
}

bool Nav2CostmapQuery::isFree(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return false;
  }
  const auto cost = costmap_->getCost(mx, my);
  return cost != nav2_costmap_2d::NO_INFORMATION && cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

bool Nav2CostmapQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

std::shared_ptr<const Nav2CostmapQuery::EdtSnapshot> Nav2CostmapQuery::getOrBuildEdt() const
{
  if (!costmap_) {
    return nullptr;
  }
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lk(edt_mtx_);
    if (edt_snapshot_ &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - edt_snapshot_->built_at).count() < 250) {
      return edt_snapshot_;
    }
  }

  int w = 0, h = 0;
  double ox = 0.0, oy = 0.0, res = 0.05;
  std::vector<unsigned char> costs;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    w = static_cast<int>(costmap_->getSizeInCellsX());
    h = static_cast<int>(costmap_->getSizeInCellsY());
    ox = costmap_->getOriginX();
    oy = costmap_->getOriginY();
    res = costmap_->getResolution();
    if (w < 2 || h < 2 || !std::isfinite(res) || res <= 0.0 || !costmap_->getCharMap()) {
      return nullptr;
    }
    const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
    costs.assign(costmap_->getCharMap(), costmap_->getCharMap() + total);
  }

  const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
  std::vector<double> dist_sq(total, 1e10);
  bool has_obs = false;
  for (size_t i = 0; i < total; ++i) {
    if (costs[i] >= nav2_costmap_2d::LETHAL_OBSTACLE) {
      dist_sq[i] = 0.0;
      has_obs = true;
    }
  }

  auto snap = std::make_shared<EdtSnapshot>();
  snap->width = w;
  snap->height = h;
  snap->origin_x = ox;
  snap->origin_y = oy;
  snap->resolution = res;
  snap->dists.resize(total, 6.0f);
  snap->built_at = now;

  if (has_obs) {
    const int n = std::max(w, h);
    std::vector<double> in_buf(n), out_buf(n), edges(n + 1);
    std::vector<int> sites(n);
    for (int y = 0; y < h; ++y) {
      const size_t off = static_cast<size_t>(y) * static_cast<size_t>(w);
      std::copy_n(dist_sq.begin() + off, w, in_buf.begin());
      edt1D(in_buf, w, out_buf, sites, edges);
      std::copy_n(out_buf.begin(), w, dist_sq.begin() + off);
    }
    for (int x = 0; x < w; ++x) {
      for (int y = 0; y < h; ++y) {
        in_buf[y] = dist_sq[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
      }
      edt1D(in_buf, h, out_buf, sites, edges);
      for (int y = 0; y < h; ++y) {
        snap->dists[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] =
          static_cast<float>(std::min(6.0, std::sqrt(std::max(0.0, out_buf[y])) * res));
      }
    }
  }

  {
    std::lock_guard<std::mutex> lk(edt_mtx_);
    edt_snapshot_ = snap;
  }
  return snap;
}

double Nav2CostmapQuery::sampleEdt(const EdtSnapshot & edt, double wx, double wy)
{
  const double cx = (wx - edt.origin_x) / edt.resolution - 0.5;
  const double cy = (wy - edt.origin_y) / edt.resolution - 0.5;
  if (!std::isfinite(cx) || !std::isfinite(cy) ||
      cx < 0.0 || cy < 0.0 || cx >= edt.width - 1 || cy >= edt.height - 1) {
    return 0.0;
  }
  const int ix = static_cast<int>(cx);
  const int iy = static_cast<int>(cy);
  const double u = cx - ix;
  const double v = cy - iy;
  const auto at = [&](int gx, int gy) -> double {
    return static_cast<double>(edt.dists[static_cast<size_t>(gy) * static_cast<size_t>(edt.width) +
                                         static_cast<size_t>(gx)]);
  };
  const double val = (1.0 - v) * ((1.0 - u) * at(ix, iy) + u * at(ix + 1, iy)) +
                     v * ((1.0 - u) * at(ix, iy + 1) + u * at(ix + 1, iy + 1));
  return std::max(0.0, val - 0.5 * edt.resolution);
}

rog_map::QueryResult Nav2CostmapQuery::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult result;
  if (!pos.allFinite()) {
    result.status = rog_map::QueryStatus::NONFINITE_INPUT;
    return result;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!worldToMap(pos.x(), pos.y(), mx, my)) {
    result.status = rog_map::QueryStatus::OUT_OF_MAP;
    return result;
  }
  const auto edt = getOrBuildEdt();
  if (!edt) {
    const auto cost = value(mx, my);
    result.ok = true;
    result.status = rog_map::QueryStatus::OK;
    result.distance = isLethalCost(cost) ? -1.0 : resolution();
    result.gradient = Eigen::Vector3d::Zero();
    return result;
  }

  const double d = sampleEdt(*edt, pos.x(), pos.y());
  const double h = 0.5 * edt->resolution;
  const double gx = (sampleEdt(*edt, pos.x() + h, pos.y()) - sampleEdt(*edt, pos.x() - h, pos.y())) / (2.0 * h);
  const double gy = (sampleEdt(*edt, pos.x(), pos.y() + h) - sampleEdt(*edt, pos.x(), pos.y() - h)) / (2.0 * h);

  result.ok = true;
  result.status = rog_map::QueryStatus::OK;
  result.distance = (d <= 1e-4 && value(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE) ? -0.05 : d;
  result.gradient = Eigen::Vector3d(
    std::isfinite(gx) ? gx : 0.0,
    std::isfinite(gy) ? gy : 0.0,
    0.0);
  return result;
}

FrameAwareRogQuery::FrameAwareRogQuery(std::shared_ptr<rog_map::MapQueryInterface> raw,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::string planning_frame,
  std::string rog_frame,
  rclcpp::Clock::SharedPtr clock,
  rclcpp::Logger logger)
: raw_(std::move(raw)), tf_(std::move(tf)), planning_frame_(std::move(planning_frame)),
  rog_frame_(std::move(rog_frame)), clock_(std::move(clock)), logger_(logger)
{
}

bool FrameAwareRogQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (!raw_) {
    return false;
  }
  Eigen::Vector3d p(wx, wy, 0.0);
  if (!transformPlanningToRog(p, p)) {
    return false;
  }
  return raw_->worldToMap(p.x(), p.y(), mx, my);
}

void FrameAwareRogQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  wx = 0.0;
  wy = 0.0;
  if (!raw_) {
    return;
  }
  double rwx = 0.0;
  double rwy = 0.0;
  raw_->mapToWorld(mx, my, rwx, rwy);
  Eigen::Vector3d p(rwx, rwy, 0.0);
  if (!transformRogToPlanning(p, p)) {
    return;
  }
  wx = p.x();
  wy = p.y();
}

unsigned int FrameAwareRogQuery::sizeX() const
{
  return raw_ ? raw_->sizeX() : 0U;
}
unsigned int FrameAwareRogQuery::sizeY() const
{
  return raw_ ? raw_->sizeY() : 0U;
}
double FrameAwareRogQuery::resolution() const
{
  return raw_ ? raw_->resolution() : 0.0;
}
double FrameAwareRogQuery::originX() const
{
  return raw_ ? raw_->originX() : 0.0;
}
double FrameAwareRogQuery::originY() const
{
  return raw_ ? raw_->originY() : 0.0;
}

uint8_t FrameAwareRogQuery::value(unsigned int mx, unsigned int my) const
{
  return raw_ ? raw_->value(mx, my) : nav2_costmap_2d::LETHAL_OBSTACLE;
}

const unsigned char * FrameAwareRogQuery::values() const
{
  return raw_ ? raw_->values() : nullptr;
}

bool FrameAwareRogQuery::copyValues(std::vector<unsigned char> & out) const
{
  return raw_ && raw_->copyValues(out);
}

bool FrameAwareRogQuery::isValid(unsigned int mx, unsigned int my) const
{
  return raw_ && raw_->isValid(mx, my);
}

bool FrameAwareRogQuery::isFree(unsigned int mx, unsigned int my) const
{
  return raw_ && raw_->isFree(mx, my);
}

bool FrameAwareRogQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

rog_map::QueryResult FrameAwareRogQuery::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult result;
  if (!pos.allFinite()) {
    result.status = rog_map::QueryStatus::NONFINITE_INPUT;
    return result;
  }
  if (!raw_) {
    result.status = rog_map::QueryStatus::SNAPSHOT_INVALID;
    return result;
  }
  Eigen::Vector3d rog_pos = pos;
  if (!transformPlanningToRog(pos, rog_pos)) {
    result.status = rog_map::QueryStatus::TF_FAILED;
    return result;
  }
  result = raw_->query(rog_pos);
  if (!result.ok) {
    return result;
  }
  Eigen::Vector3d planning_grad = Eigen::Vector3d::Zero();
  if (rotateRogToPlanning(result.gradient, planning_grad)) {
    result.gradient = planning_grad;
  }
  if (!std::isfinite(result.distance) || !result.gradient.allFinite()) {
    result.ok = false;
    result.status = rog_map::QueryStatus::NONFINITE_OUTPUT;
  }
  return result;
}

bool FrameAwareRogQuery::transformPlanningToRog(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(rog_frame_, planning_frame_, tf2::TimePointZero);
    out = transformPoint(tf, in);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      2000,
      "[MincoPlanner] TF %s -> %s failed for ROGMap dynamic query: %s",
      planning_frame_.c_str(),
      rog_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool FrameAwareRogQuery::transformRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(planning_frame_, rog_frame_, tf2::TimePointZero);
    out = transformPoint(tf, in);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      2000,
      "[MincoPlanner] TF %s -> %s failed for ROGMap dynamic query: %s",
      rog_frame_.c_str(),
      planning_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool FrameAwareRogQuery::rotateRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(planning_frame_, rog_frame_, tf2::TimePointZero);
    out = rotateVector(tf, in);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}


FusedPriorAndRogQuery::FusedPriorAndRogQuery(
  std::shared_ptr<rog_map::MapQueryInterface> rog_query,
  std::shared_ptr<rog_map::MapQueryInterface> prior_query)
: rog_(std::move(rog_query)), prior_(std::move(prior_query))
{
}

bool FusedPriorAndRogQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  return rog_ && rog_->worldToMap(wx, wy, mx, my);
}
void FusedPriorAndRogQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  if (rog_) {
    rog_->mapToWorld(mx, my, wx, wy);
  } else {
    wx = 0.0;
    wy = 0.0;
  }
}
unsigned int FusedPriorAndRogQuery::sizeX() const { return rog_ ? rog_->sizeX() : 0U; }
unsigned int FusedPriorAndRogQuery::sizeY() const { return rog_ ? rog_->sizeY() : 0U; }
double FusedPriorAndRogQuery::resolution() const { return rog_ ? rog_->resolution() : 0.0; }
double FusedPriorAndRogQuery::originX() const { return rog_ ? rog_->originX() : 0.0; }
double FusedPriorAndRogQuery::originY() const { return rog_ ? rog_->originY() : 0.0; }
uint8_t FusedPriorAndRogQuery::value(unsigned int mx, unsigned int my) const
{
  return rog_ ? rog_->value(mx, my) : nav2_costmap_2d::LETHAL_OBSTACLE;
}
const unsigned char * FusedPriorAndRogQuery::values() const { return rog_ ? rog_->values() : nullptr; }
bool FusedPriorAndRogQuery::copyValues(std::vector<unsigned char> & out) const
{
  return rog_ && rog_->copyValues(out);
}
bool FusedPriorAndRogQuery::isValid(unsigned int mx, unsigned int my) const
{
  return rog_ && rog_->isValid(mx, my);
}
bool FusedPriorAndRogQuery::isFree(unsigned int mx, unsigned int my) const
{
  return rog_ && rog_->isFree(mx, my);
}
bool FusedPriorAndRogQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto res = query(pos);
  dist = res.distance;
  grad = res.gradient;
  return res.ok;
}
rog_map::QueryResult FusedPriorAndRogQuery::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult res;
  if (!rog_) {
    return prior_ ? prior_->query(pos) : res;
  }
  res = rog_->query(pos);
  if (!res.ok) {
    // When a trajectory tail extends slightly past the sliding local ROG-Map window,
    // seamlessly fall back to the global static+dynamic costmap EDT instead of triggering
    // a false OUT_OF_MAP emergency brake.
    if (prior_ && res.status == rog_map::QueryStatus::OUT_OF_MAP) {
      const auto prior_res = prior_->query(pos);
      if (prior_res.ok && std::isfinite(prior_res.distance)) {
        return prior_res;
      }
    }
    return res;
  }
  if (prior_) {
    const auto prior_res = prior_->query(pos);
    if (prior_res.ok && std::isfinite(prior_res.distance) && prior_res.distance < res.distance) {
      res.distance = prior_res.distance;
      res.gradient = prior_res.gradient;
    }
  }
  return res;
}

}  // namespace minco_planner
