#include "minco_core/components/global_path_searcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <string>

namespace minco_planner {

namespace {

bool projectStartToFreeCell(
  const std::shared_ptr<rog_map::MapQueryInterface> & map, unsigned int & mx, unsigned int & my)
{
  if (!map || map->isFree(mx, my)) {
    return true;
  }
  const unsigned int nx = map->sizeX();
  const unsigned int ny = map->sizeY();
  const int dx4[4] = {1, -1, 0, 0};
  const int dy4[4] = {0, 0, 1, -1};
  for (int k = 0; k < 4; ++k) {
    int sx = static_cast<int>(mx) + dx4[k];
    int sy = static_cast<int>(my) + dy4[k];
    if (sx < 0 || sy < 0 || sx >= static_cast<int>(nx) || sy >= static_cast<int>(ny)) {
      continue;
    }
    if (map->isFree(static_cast<unsigned int>(sx), static_cast<unsigned int>(sy))) {
      mx = static_cast<unsigned int>(sx);
      my = static_cast<unsigned int>(sy);
      return true;
    }
  }
  constexpr int kMaxRadius = 50;
  for (int r = 1; r <= kMaxRadius; ++r) {
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (std::abs(dx) != r && std::abs(dy) != r) {
          continue;
        }
        int cx = static_cast<int>(mx) + dx;
        int cy = static_cast<int>(my) + dy;
        if (cx < 0 || cy < 0 || cx >= static_cast<int>(nx) || cy >= static_cast<int>(ny)) {
          continue;
        }
        if (map->isFree(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy))) {
          mx = static_cast<unsigned int>(cx);
          my = static_cast<unsigned int>(cy);
          return true;
        }
      }
    }
  }
  return false;
}

const char * cellCostLabel(const unsigned char cost)
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return "unknown";
  }
  if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    return "blocked/inflated";
  }
  if (cost > 128u) {
    return "high-cost";
  }
  return "free";
}

bool smacTraversableCost(const unsigned char cost, const bool allow_unknown)
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown;
  }
  return cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

void logCellDiagnostics(const rclcpp::Logger & logger,
  const std::shared_ptr<rog_map::MapQueryInterface> & query,
  const std::string & source,
  const std::string & label,
  unsigned int mx,
  unsigned int my,
  bool allow_unknown)
{
  if (!query || !query->isValid(mx, my)) {
    RCLCPP_WARN(logger,
      "[MincoPlanner] %s %s cell=(%u,%u) is invalid for map size=%ux%u",
      source.c_str(),
      label.c_str(),
      mx,
      my,
      query ? query->sizeX() : 0U,
      query ? query->sizeY() : 0U);
    return;
  }

  double wx = 0.0;
  double wy = 0.0;
  query->mapToWorld(mx, my, wx, wy);
  const unsigned char cost = query->value(mx, my);

  int valid = 0;
  int unknown = 0;
  int free = 0;
  int blocked = 0;
  int smac_traversable = 0;
  int invalid = 0;
  constexpr int kRadius = 2;
  for (int dy = -kRadius; dy <= kRadius; ++dy) {
    for (int dx = -kRadius; dx <= kRadius; ++dx) {
      const int cx = static_cast<int>(mx) + dx;
      const int cy = static_cast<int>(my) + dy;
      if (cx < 0 || cy < 0 || cx >= static_cast<int>(query->sizeX()) ||
          cy >= static_cast<int>(query->sizeY())) {
        ++invalid;
        continue;
      }
      const unsigned int ux = static_cast<unsigned int>(cx);
      const unsigned int uy = static_cast<unsigned int>(cy);
      const unsigned char nb_cost = query->value(ux, uy);
      ++valid;
      if (nb_cost == nav2_costmap_2d::NO_INFORMATION) {
        ++unknown;
      } else if (nb_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        ++blocked;
      } else {
        ++free;
      }
      if (smacTraversableCost(nb_cost, allow_unknown)) {
        ++smac_traversable;
      }
    }
  }

  RCLCPP_WARN(logger,
    "[MincoPlanner] %s %s diag: cell=(%u,%u) world=(%.3f,%.3f) cost=%u(%s) query_free=%s "
    "smac_traversable=%s allow_unknown=%s 5x5(valid=%d invalid=%d free=%d unknown=%d blocked=%d "
    "smac_traversable=%d)",
    source.c_str(),
    label.c_str(),
    mx,
    my,
    wx,
    wy,
    static_cast<unsigned int>(cost),
    cellCostLabel(cost),
    query->isFree(mx, my) ? "true" : "false",
    smacTraversableCost(cost, allow_unknown) ? "true" : "false",
    allow_unknown ? "true" : "false",
    valid,
    invalid,
    free,
    unknown,
    blocked,
    smac_traversable);
}


// Local-ROI exact Euclidean distance transform + soft wall-clearance optimizer
// (ported from pb_nav2_plugins::ClearancePlanner: keeps global_costmap inflation tight
// at 0.32/0.55 m so narrow passages stay open, while pushing turns to 0.62 m clearance
// and auto-centering narrow gaps).
void distanceLine1D(
  const std::vector<double> & input, int n, std::vector<double> & output,
  std::vector<int> & sites, std::vector<double> & edges)
{
  int k = 0;
  sites[0] = 0;
  edges[0] = -std::numeric_limits<double>::infinity();
  edges[1] = std::numeric_limits<double>::infinity();
  for (int i = 1; i < n; ++i) {
    const auto intersect = [&](int s) {
      return (input[i] + double(i) * i - input[s] - double(s) * s) / (2.0 * (i - s));
    };
    double b = intersect(sites[k]);
    while (b <= edges[k]) {
      b = intersect(sites[--k]);
    }
    sites[++k] = i;
    edges[k] = b;
    edges[k + 1] = std::numeric_limits<double>::infinity();
  }
  k = 0;
  for (int i = 0; i < n; ++i) {
    while (edges[k + 1] < i) {
      ++k;
    }
    const double d = i - sites[k];
    output[i] = d * d + input[sites[k]];
  }
}

void applySoftClearancePush(
  const std::shared_ptr<rog_map::MapQueryInterface> & query,
  nav_msgs::msg::Path & plan,
  std::vector<geometry_msgs::msg::PoseStamped> & latest_global_path,
  double curve_clearance = 0.62,
  double bend_escape = 0.45)
{
  if (!query || plan.poses.size() < 4U) {
    return;
  }
  const unsigned int nx = query->sizeX();
  const unsigned int ny = query->sizeY();
  const double res = query->resolution();
  const double ox = query->originX();
  const double oy = query->originY();
  if (nx < 2U || ny < 2U || !std::isfinite(res) || res <= 1e-6) {
    return;
  }

  // Resample global path to ~0.15 m spacing for smooth, fast gradient descent.
  struct Pt {
    double x{0.0}, y{0.0};
    Pt operator+(Pt o) const { return {x + o.x, y + o.y}; }
    Pt operator-(Pt o) const { return {x - o.x, y - o.y}; }
    Pt operator*(double s) const { return {x * s, y * s}; }
    double len() const { return std::hypot(x, y); }
  };
  std::vector<double> arc{0.0};
  arc.reserve(plan.poses.size());
  for (size_t i = 1; i < plan.poses.size(); ++i) {
    const double dx = plan.poses[i].pose.position.x - plan.poses[i - 1].pose.position.x;
    const double dy = plan.poses[i].pose.position.y - plan.poses[i - 1].pose.position.y;
    arc.push_back(arc.back() + std::hypot(dx, dy));
  }
  const double total_len = arc.back();
  if (!std::isfinite(total_len) || total_len < 0.50 || total_len > 200.0) {
    return;
  }
  const size_t count = std::max<size_t>(3U, static_cast<size_t>(std::ceil(total_len / 0.15)));
  std::vector<Pt> anchor;
  anchor.reserve(count + 1U);
  anchor.push_back({plan.poses.front().pose.position.x, plan.poses.front().pose.position.y});
  for (size_t i = 1, j = 1; i < count; ++i) {
    const double s = total_len * static_cast<double>(i) / static_cast<double>(count);
    while (j + 1U < arc.size() && arc[j] <= s) {
      ++j;
    }
    const double denom = std::max(1e-9, arc[j] - arc[j - 1U]);
    const double frac = (s - arc[j - 1U]) / denom;
    const auto & a = plan.poses[j - 1U].pose.position;
    const auto & b = plan.poses[j].pose.position;
    anchor.push_back({a.x + (b.x - a.x) * frac, a.y + (b.y - a.y) * frac});
  }
  anchor.push_back({plan.poses.back().pose.position.x, plan.poses.back().pose.position.y});

  // Compute tight ROI around path padded by 1.5 m.
  double min_wx = anchor[0].x, max_wx = anchor[0].x;
  double min_wy = anchor[0].y, max_wy = anchor[0].y;
  for (const auto & p : anchor) {
    min_wx = std::min(min_wx, p.x);
    max_wx = std::max(max_wx, p.x);
    min_wy = std::min(min_wy, p.y);
    max_wy = std::max(max_wy, p.y);
  }
  const int pad = static_cast<int>(std::ceil(1.5 / res));
  const int x0 = std::max(0, static_cast<int>(std::floor((min_wx - ox) / res)) - pad);
  const int y0 = std::max(0, static_cast<int>(std::floor((min_wy - oy) / res)) - pad);
  const int x1 = std::min(static_cast<int>(nx) - 1, static_cast<int>(std::ceil((max_wx - ox) / res)) + pad);
  const int y1 = std::min(static_cast<int>(ny) - 1, static_cast<int>(std::ceil((max_wy - oy) / res)) + pad);
  const int w = x1 - x0 + 1;
  const int h = y1 - y0 + 1;
  if (w < 3 || h < 3 || static_cast<size_t>(w) * static_cast<size_t>(h) > 400000U) {
    return;
  }

  // Build exact 2D EDT to LETHAL_OBSTACLE cells (cost >= 254) inside ROI.
  std::vector<double> dists(static_cast<size_t>(w) * static_cast<size_t>(h), 1e10);
  bool has_obs = false;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const uint8_t c = query->value(static_cast<unsigned int>(x0 + x), static_cast<unsigned int>(y0 + y));
      if (c == nav2_costmap_2d::LETHAL_OBSTACLE) {
        dists[static_cast<size_t>(y) * w + x] = 0.0;
        has_obs = true;
      }
    }
  }
  if (!has_obs) {
    return;
  }
  const int nmax = std::max(w, h);
  std::vector<double> in_buf(nmax), out_buf(nmax), edges(nmax + 1);
  std::vector<int> sites(nmax);
  for (int y = 0; y < h; ++y) {
    const size_t off = static_cast<size_t>(y) * w;
    std::copy_n(dists.begin() + off, w, in_buf.begin());
    distanceLine1D(in_buf, w, out_buf, sites, edges);
    std::copy_n(out_buf.begin(), w, dists.begin() + off);
  }
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      in_buf[y] = dists[static_cast<size_t>(y) * w + x];
    }
    distanceLine1D(in_buf, h, out_buf, sites, edges);
    for (int y = 0; y < h; ++y) {
      dists[static_cast<size_t>(y) * w + x] = std::sqrt(out_buf[y]) * res;
    }
  }

  const auto dist_at = [&](Pt p) -> double {
    const double cx = (p.x - ox) / res - 0.5 - static_cast<double>(x0);
    const double cy = (p.y - oy) / res - 0.5 - static_cast<double>(y0);
    if (!std::isfinite(cx) || !std::isfinite(cy) || cx < 0.0 || cy < 0.0 || cx >= w - 1 || cy >= h - 1) {
      return 0.0;
    }
    const int ix = static_cast<int>(cx), iy = static_cast<int>(cy);
    const double u = cx - ix, v = cy - iy;
    const auto d = [&](int gx, int gy) { return dists[static_cast<size_t>(gy) * w + gx]; };
    const double val = (1.0 - v) * ((1.0 - u) * d(ix, iy) + u * d(ix + 1, iy)) +
                       v * ((1.0 - u) * d(ix, iy + 1) + u * d(ix + 1, iy + 1));
    return std::max(0.0, val - 0.5 * res);
  };
  const auto grad_at = [&](Pt p) -> Pt {
    const double r = 0.5 * res;
    return Pt{dist_at({p.x + r, p.y}) - dist_at({p.x - r, p.y}),
              dist_at({p.x, p.y + r}) - dist_at({p.x, p.y - r})} * (0.5 / r);
  };

  // Soft clearance + bend-escape gradient descent (same objective as ClearancePlanner).
  auto eval_cost = [&](const std::vector<Pt> & pts, std::vector<Pt> & grad) -> double {
    std::fill(grad.begin(), grad.end(), Pt{});
    constexpr double bend_w = 8.0;
    double total = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
      const Pt a = pts[i - 1], b = pts[i], span = b - a;
      const double length = span.len();
      const Pt along = span * (1.0 / std::max(length, 1e-6));
      total += length;
      grad[i - 1] = grad[i - 1] - along;
      grad[i] = grad[i] + along;
      for (double ratio : {0.25, 0.5, 0.75, 1.0}) {
        const Pt at = a + span * ratio;
        const double missing = curve_clearance - dist_at(at);
        if (missing <= 0.0) {
          continue;
        }
        total += 110.0 * missing * missing;
        const Pt fix = grad_at(at) * (-220.0 * missing);
        grad[i - 1] = grad[i - 1] + fix * (1.0 - ratio);
        grad[i] = grad[i] + fix * ratio;
      }
      if (bend_escape > 0.0 && i + 3 < pts.size() && length > 1e-6) {
        for (double ahead : {0.5 * bend_escape, bend_escape}) {
          const Pt stop = b + along * ahead;
          const double missing = std::min(curve_clearance, 0.70) - dist_at(stop);
          if (missing <= 0.0) {
            continue;
          }
          constexpr double w_esc = 36.0;
          total += w_esc * missing * missing;
          const Pt fix = grad_at(stop) * (-2.0 * w_esc * missing);
          const Pt parallel = along * (along.x * fix.x + along.y * fix.y);
          const Pt rot = (fix - parallel) * (ahead / length);
          grad[i - 1] = grad[i - 1] - rot;
          grad[i] = grad[i] + fix + rot;
        }
      }
      if (i + 1 >= pts.size()) {
        continue;
      }
      const Pt bend = a - b * 2.0 + pts[i + 1];
      const Pt restore = b - anchor[i];
      total += bend_w * bend.len() * bend.len() + 0.02 * restore.len() * restore.len();
      grad[i - 1] = grad[i - 1] + bend * (2.0 * bend_w);
      grad[i] = grad[i] - bend * (4.0 * bend_w) + restore * 0.04;
      grad[i + 1] = grad[i + 1] + bend * (2.0 * bend_w);
    }
    return total;
  };

  std::vector<Pt> pts = anchor, trial = anchor;
  std::vector<Pt> grad(pts.size()), trial_grad(pts.size());
  double best_cost = eval_cost(pts, grad);
  double step = 0.025;
  for (int iter = 0; iter < 30 && step > 1e-4; ++iter) {
    double max_g = 0.0;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      max_g = std::max(max_g, grad[i].len());
    }
    if (max_g < 1e-4) {
      break;
    }
    trial[0] = pts[0];
    trial.back() = pts.back();
    const double scale = step / std::max(1.0, max_g);
    bool valid = true;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      trial[i] = pts[i] - grad[i] * scale;
      const double d_new = dist_at(trial[i]);
      const double d_orig = dist_at(anchor[i]);
      // Never push into a wall or below physical safety floor.
      if (d_new < std::min(0.34, d_orig)) {
        valid = false;
        break;
      }
    }
    if (!valid) {
      step *= 0.5;
      continue;
    }
    const double cand_cost = eval_cost(trial, trial_grad);
    if (cand_cost < best_cost) {
      pts.swap(trial);
      grad.swap(trial_grad);
      best_cost = cand_cost;
      step = std::min(0.04, step * 1.15);
    } else {
      step *= 0.5;
    }
  }

  // Write pushed poses back into plan and latest_global_path.
  const auto header = plan.header;
  const auto end_orient = plan.poses.back().pose.orientation;
  plan.poses.clear();
  latest_global_path.clear();
  plan.poses.reserve(pts.size());
  latest_global_path.reserve(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = header;
    pose.pose.position.x = pts[i].x;
    pose.pose.position.y = pts[i].y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = (i + 1U == pts.size()) ? end_orient : geometry_msgs::msg::Quaternion{};
    if (i + 1U != pts.size()) {
      pose.pose.orientation.w = 1.0;
    }
    plan.poses.push_back(pose);
    latest_global_path.push_back(pose);
  }
}

}  // namespace

void GlobalPathSearcher::configure(std::shared_ptr<tf2_ros::Buffer> tf,
  Astar * astar,
  smac::SmacPlanner2DSimple * smac,
  bool use_smac,
  bool allow_unknown,
  double tolerance,
  rclcpp::Clock::SharedPtr clock,
  rclcpp::Logger logger)
{
  tf_ = std::move(tf);
  astar_ = astar;
  smac_ = smac;
  use_smac_ = use_smac;
  allow_unknown_ = allow_unknown;
  tolerance_ = tolerance;
  clock_ = std::move(clock);
  logger_ = logger;
}

void GlobalPathSearcher::setQuery(const std::shared_ptr<rog_map::MapQueryInterface> & global_query)
{
  global_query_ = global_query;
  if (astar_) {
    astar_->setMap(global_query_);
  }
  if (smac_ && global_query_) {
    smac_->setMap(global_query_);
  }
}

bool GlobalPathSearcher::normalizePoseToFrame(const geometry_msgs::msg::PoseStamped & in,
  const std::string & fallback_frame,
  const std::string & target_frame,
  const std::string & context,
  geometry_msgs::msg::PoseStamped & out) const
{
  out = in;
  if (out.header.frame_id.empty()) {
    out.header.frame_id = fallback_frame;
    RCLCPP_WARN(logger_,
      "[MincoPlanner] %s pose frame is empty, treating it as %s.",
      context.c_str(),
      fallback_frame.c_str());
  }

  if (out.header.frame_id == target_frame) {
    out.header.frame_id = target_frame;
    return true;
  }

  if (!tf_) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] Cannot transform %s pose from %s to %s: TF buffer is null.",
      context.c_str(),
      out.header.frame_id.c_str(),
      target_frame.c_str());
    return false;
  }

  try {
    out = tf_->transform(out, target_frame);
    out.header.frame_id = target_frame;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] Failed to transform %s pose from %s to %s: %s",
      context.c_str(),
      in.header.frame_id.c_str(),
      target_frame.c_str(),
      ex.what());
    return false;
  }
}

bool GlobalPathSearcher::plan(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const PlannerModeContext & mode_context,
  std::function<bool()> cancel_checker,
  std::vector<geometry_msgs::msg::PoseStamped> & latest_global_path)
{
  if (mode_context.mode() == PlannerMode::PRIORMAP) {
    return planPriorMap(start, goal, mode_context, cancel_checker, latest_global_path);
  }
  return planExploration(start, goal, mode_context, cancel_checker, latest_global_path);
}

bool GlobalPathSearcher::planPriorMap(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const PlannerModeContext & mode_context,
  const std::function<bool()> & cancel_checker,
  std::vector<geometry_msgs::msg::PoseStamped> & latest_global_path)
{
  if (!astar_ || !mode_context.globalQuery()) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] Nav2 costmap global search query is unavailable.");
    return false;
  }

  geometry_msgs::msg::PoseStamped start_map;
  geometry_msgs::msg::PoseStamped goal_map;
  if (!normalizePoseToFrame(
        start, mode_context.mapFrame(), mode_context.mapFrame(), "PRIORMAP start", start_map) ||
      !normalizePoseToFrame(
        goal, mode_context.mapFrame(), mode_context.mapFrame(), "PRIORMAP goal", goal_map)) {
    return false;
  }

  nav_msgs::msg::Path dummy;
  dummy.header.stamp = clock_->now();
  dummy.header.frame_id = mode_context.outputFrame();

  return makePlanOnQuery(start_map.pose,
    goal_map.pose,
    mode_context.globalQuery(),
    mode_context.outputFrame(),
    "Nav2 costmap",
    tolerance_,
    cancel_checker,
    dummy,
    latest_global_path);
}

bool GlobalPathSearcher::planExploration(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const PlannerModeContext & mode_context,
  const std::function<bool()> & cancel_checker,
  std::vector<geometry_msgs::msg::PoseStamped> & latest_global_path)
{
  const auto query = mode_context.globalQuery();
  if (!astar_ || !query) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] ROGMap global search query is unavailable.");
    return false;
  }

  geometry_msgs::msg::PoseStamped start_rog;
  geometry_msgs::msg::PoseStamped goal_rog;
  if (!normalizePoseToFrame(
        start, mode_context.rogFrame(), mode_context.rogFrame(), "EXPLORATION start", start_rog) ||
      !normalizePoseToFrame(
        goal, mode_context.rogFrame(), mode_context.rogFrame(), "EXPLORATION goal", goal_rog)) {
    return false;
  }

  unsigned int sx = 0;
  unsigned int sy = 0;
  if (!query->worldToMap(start_rog.pose.position.x, start_rog.pose.position.y, sx, sy)) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] ROGMap boundary check failed: EXPLORATION start (%.2f, %.2f) is outside ROGMap.",
      start_rog.pose.position.x,
      start_rog.pose.position.y);
    return false;
  }

  unsigned int gx = 0;
  unsigned int gy = 0;
  const bool goal_inside = query->worldToMap(goal_rog.pose.position.x, goal_rog.pose.position.y, gx, gy);
  bool goal_traversable = false;
  if (goal_inside) {
    const unsigned char goal_cost = query->value(gx, gy);
    goal_traversable = goal_cost == nav2_costmap_2d::NO_INFORMATION
                         ? !mode_context.explorationUnknownAsOccupied()
                         : goal_cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  }
  if (goal_traversable) {
    nav_msgs::msg::Path direct_plan;
    direct_plan.header.stamp = clock_->now();
    direct_plan.header.frame_id = mode_context.outputFrame();
    if (makePlanOnQuery(start_rog.pose,
          goal_rog.pose,
          query,
          mode_context.outputFrame(),
          "ROGMap",
          tolerance_,
          cancel_checker,
          direct_plan,
          latest_global_path)) {
      return true;
    }
    RCLCPP_WARN(logger_,
      "[MincoPlanner] Exploration goal is inside ROGMap and traversable but unreachable; "
      "fallback to reachable boundary search.");
  }

  const unsigned int nx = query->sizeX();
  const unsigned int ny = query->sizeY();
  if (nx == 0U || ny == 0U) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] ROGMap boundary search failed: empty ROGMap.");
    return false;
  }

  std::vector<unsigned char> costs;
  const size_t map_size = static_cast<size_t>(nx) * static_cast<size_t>(ny);
  if (!query->copyValues(costs) || costs.size() != map_size) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] ROGMap boundary search failed: cannot copy ROGMap values.");
    return false;
  }

  const auto index_of = [nx](unsigned int x, unsigned int y) {
    return static_cast<size_t>(y) * static_cast<size_t>(nx) + static_cast<size_t>(x);
  };

  const bool allow_unknown = !mode_context.explorationUnknownAsOccupied();
  const auto traversable = [&costs, allow_unknown](size_t idx) {
    const unsigned char cost = costs[idx];
    if (cost == nav2_costmap_2d::NO_INFORMATION) {
      return allow_unknown;
    }
    return cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  };

  const size_t start_idx = index_of(sx, sy);
  if (!traversable(start_idx)) {
    projectStartToFreeCell(query, sx, sy);
  }

  const double resolution = std::max(1e-6, query->resolution());
  const int margin_cells =
    std::max(1, static_cast<int>(std::ceil(mode_context.explorationBoundaryMargin() / resolution)));

  struct QueueNode
  {
    size_t idx{0};
    double cost{0.0};
    bool operator>(const QueueNode & other) const { return cost > other.cost; }
  };

  std::vector<double> dist(map_size, std::numeric_limits<double>::infinity());
  std::vector<int> parent(map_size, -1);
  std::vector<uint8_t> closed(map_size, 0U);
  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;

  const size_t updated_start_idx = index_of(sx, sy);
  if (!traversable(updated_start_idx)) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] EXPLORATION start cell is not traversable in ROGMap.");
    return false;
  }
  dist[updated_start_idx] = 0.0;
  open.push(QueueNode{updated_start_idx, 0.0});

  const Eigen::Vector2d start_xy(start_rog.pose.position.x, start_rog.pose.position.y);
  const Eigen::Vector2d goal_dir =
    (Eigen::Vector2d(goal_rog.pose.position.x, goal_rog.pose.position.y) - start_xy);
  Eigen::Vector2d goal_dir_norm = Eigen::Vector2d::Zero();
  if (goal_dir.norm() > 1e-6) {
    goal_dir_norm = goal_dir.normalized();
  }

  size_t best_idx = map_size;
  double best_score = std::numeric_limits<double>::infinity();
  const int offsets[8][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1}};

  while (!open.empty()) {
    if (cancel_checker && cancel_checker()) {
      return false;
    }
    const QueueNode current = open.top();
    open.pop();
    if (closed[current.idx]) {
      continue;
    }
    closed[current.idx] = 1U;

    const unsigned int cx = static_cast<unsigned int>(current.idx % nx);
    const unsigned int cy = static_cast<unsigned int>(current.idx / nx);
    const int min_edge_dist = std::min({static_cast<int>(cx),
      static_cast<int>(cy),
      static_cast<int>(nx - 1U - cx),
      static_cast<int>(ny - 1U - cy)});
    if (min_edge_dist <= margin_cells) {
      double wx = 0.0;
      double wy = 0.0;
      query->mapToWorld(cx, cy, wx, wy);
      double score = current.cost;
      if (mode_context.explorationPreferGoalDirection() && goal_dir_norm.norm() > 1e-6) {
        Eigen::Vector2d candidate_dir(wx - start_xy.x(), wy - start_xy.y());
        if (candidate_dir.norm() > 1e-6) {
          const double align = candidate_dir.normalized().dot(goal_dir_norm);
          score += (1.0 - align) * std::max(1.0, mode_context.explorationBoundaryMargin());
        }
      }
      if (score < best_score) {
        best_score = score;
        best_idx = current.idx;
      }
    }

    for (const auto & offset : offsets) {
      const int nx_i = static_cast<int>(cx) + offset[0];
      const int ny_i = static_cast<int>(cy) + offset[1];
      if (nx_i < 0 || ny_i < 0 || nx_i >= static_cast<int>(nx) || ny_i >= static_cast<int>(ny)) {
        continue;
      }
      const unsigned int nbx = static_cast<unsigned int>(nx_i);
      const unsigned int nby = static_cast<unsigned int>(ny_i);
      const size_t nb_idx = index_of(nbx, nby);
      if (closed[nb_idx] || !traversable(nb_idx)) {
        continue;
      }
      const bool diagonal = std::abs(offset[0]) + std::abs(offset[1]) == 2;
      const double step = (diagonal ? 1.41421356237 : 1.0) * resolution;
      const double next_dist = current.cost + step;
      if (next_dist < dist[nb_idx]) {
        dist[nb_idx] = next_dist;
        parent[nb_idx] = static_cast<int>(current.idx);
        open.push(QueueNode{nb_idx, next_dist});
      }
    }
  }

  if (best_idx >= map_size) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] EXPLORATION cannot find a reachable ROGMap boundary candidate.");
    return false;
  }

  std::vector<size_t> reversed;
  for (size_t idx = best_idx;;) {
    reversed.push_back(idx);
    if (idx == updated_start_idx) {
      break;
    }
    const int p = parent[idx];
    if (p < 0) {
      RCLCPP_ERROR(logger_, "[MincoPlanner] EXPLORATION boundary path reconstruction failed.");
      return false;
    }
    idx = static_cast<size_t>(p);
  }

  latest_global_path.clear();
  latest_global_path.reserve(reversed.size());
  for (auto it = reversed.rbegin(); it != reversed.rend(); ++it) {
    const unsigned int x = static_cast<unsigned int>(*it % nx);
    const unsigned int y = static_cast<unsigned int>(*it / nx);
    double wx = 0.0;
    double wy = 0.0;
    query->mapToWorld(x, y, wx, wy);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = clock_->now();
    pose.header.frame_id = mode_context.outputFrame();
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    latest_global_path.push_back(pose);
  }
  return latest_global_path.size() >= 2U;
}

bool GlobalPathSearcher::makePlan(const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal,
  const PlannerModeContext & mode_context,
  double tolerance,
  std::function<bool()> cancel_checker,
  nav_msgs::msg::Path & plan)
{
  std::vector<geometry_msgs::msg::PoseStamped> ignored_path;
  return makePlanOnQuery(start,
    goal,
    mode_context.globalQuery(),
    mode_context.outputFrame(),
    mode_context.mode() == PlannerMode::PRIORMAP ? "Nav2 costmap" : "ROGMap",
    tolerance,
    cancel_checker,
    plan,
    ignored_path);
}

bool GlobalPathSearcher::makePlanOnQuery(const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal,
  const std::shared_ptr<rog_map::MapQueryInterface> & query,
  const std::string & output_frame,
  const std::string & failure_source,
  double tolerance,
  std::function<bool()> cancel_checker,
  nav_msgs::msg::Path & plan,
  std::vector<geometry_msgs::msg::PoseStamped> & latest_global_path)
{
  plan.poses.clear();
  plan.header.stamp = clock_->now();
  plan.header.frame_id = output_frame;
  if (!query) {
    RCLCPP_ERROR(
      logger_, "[MincoPlanner] %s query is not available for global planning.", failure_source.c_str());
    return false;
  }

  double wx = start.position.x;
  double wy = start.position.y;
  unsigned int mx_start = 0;
  unsigned int my_start = 0;
  if (!query->worldToMap(wx, wy, mx_start, my_start)) {
    RCLCPP_ERROR(logger_,
      "%s worldToMap failed for start world coordinates (%.2f, %.2f). "
      "map size=%ux%u origin=(%.3f, %.3f) resolution=%.3f frame=%s",
      failure_source.c_str(),
      wx,
      wy,
      query->sizeX(),
      query->sizeY(),
      query->originX(),
      query->originY(),
      query->resolution(),
      output_frame.c_str());
    return false;
  }

  const unsigned int raw_mx_start = mx_start;
  const unsigned int raw_my_start = my_start;
  if (!projectStartToFreeCell(query, mx_start, my_start)) {
    RCLCPP_ERROR(logger_,
      "%s failed to project start cell to a traversable free cell near world coordinates (%.2f, %.2f)",
      failure_source.c_str(),
      wx,
      wy);
    logCellDiagnostics(logger_, query, failure_source, "start(raw)", raw_mx_start, raw_my_start, allow_unknown_);
    return false;
  }

  wx = goal.position.x;
  wy = goal.position.y;
  unsigned int mx_goal = 0;
  unsigned int my_goal = 0;
  if (!query->worldToMap(wx, wy, mx_goal, my_goal)) {
    RCLCPP_ERROR(logger_,
      "%s worldToMap failed for goal world coordinates (%.2f, %.2f). "
      "map size=%ux%u origin=(%.3f, %.3f) resolution=%.3f frame=%s",
      failure_source.c_str(),
      wx,
      wy,
      query->sizeX(),
      query->sizeY(),
      query->originX(),
      query->originY(),
      query->resolution(),
      output_frame.c_str());
    return false;
  }
  unsigned int nx = query->sizeX();
  unsigned int ny = query->sizeY();
  const unsigned char start_cost = query->value(mx_start, my_start);
  const unsigned char goal_cost = query->value(mx_goal, my_goal);
  RCLCPP_INFO(logger_,
    "[MincoPlanner] %s global search input: planner=%s frame=%s map=%ux%u origin=(%.3f,%.3f) "
    "res=%.3f tolerance=%.3f allow_unknown=%s start_world=(%.3f,%.3f) start_cell=(%u,%u)->(%u,%u) "
    "start_cost=%u(%s) goal_world=(%.3f,%.3f) goal_cell=(%u,%u) goal_cost=%u(%s)",
    failure_source.c_str(),
    (use_smac_ && smac_) ? "SMAC2D" : "Astar",
    output_frame.c_str(),
    nx,
    ny,
    query->originX(),
    query->originY(),
    query->resolution(),
    tolerance,
    allow_unknown_ ? "true" : "false",
    start.position.x,
    start.position.y,
    raw_mx_start,
    raw_my_start,
    mx_start,
    my_start,
    static_cast<unsigned int>(start_cost),
    cellCostLabel(start_cost),
    goal.position.x,
    goal.position.y,
    mx_goal,
    my_goal,
    static_cast<unsigned int>(goal_cost),
    cellCostLabel(goal_cost));

  if (use_smac_ && smac_) {
    smac::SmacPlanner2DSimple::CoordinateVector smac_path;
    bool smac_success = smac_->createPath(mx_start, my_start, mx_goal, my_goal, smac_path, cancel_checker);

    if (!smac_success || smac_path.size() < 2) {
      RCLCPP_ERROR(logger_,
        "SMAC 2D: Failed to find path (success=%s, path_size=%zu). See endpoint diagnostics below.",
        smac_success ? "true" : "false",
        smac_path.size());
      if (raw_mx_start != mx_start || raw_my_start != my_start) {
        logCellDiagnostics(
          logger_, query, failure_source, "start(raw-before-projection)", raw_mx_start, raw_my_start, allow_unknown_);
      }
      logCellDiagnostics(logger_, query, failure_source, "start(used)", mx_start, my_start, allow_unknown_);
      logCellDiagnostics(logger_, query, failure_source, "goal", mx_goal, my_goal, allow_unknown_);
      return false;
    }

    latest_global_path.clear();
    latest_global_path.reserve(smac_path.size());
    plan.poses.reserve(smac_path.size());

    for (auto it = smac_path.rbegin(); it != smac_path.rend(); ++it) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = plan.header;

      double path_wx = 0.0;
      double path_wy = 0.0;
      query->mapToWorld(
        static_cast<unsigned int>(it->x), static_cast<unsigned int>(it->y), path_wx, path_wy);

      pose.pose.position.x = path_wx;
      pose.pose.position.y = path_wy;
      pose.pose.position.z = 0.0;
      pose.pose.orientation.w = 1.0;
      latest_global_path.push_back(pose);
      plan.poses.push_back(pose);
    }
  } else {
    if (!astar_) {
      return false;
    }
    astar_->setSize(nx, ny);
    astar_->setStart(static_cast<int>(mx_start), static_cast<int>(my_start));
    astar_->setGoal(static_cast<int>(mx_goal), static_cast<int>(my_goal));
    astar_->setupNavFn(true);
    std::vector<unsigned char> query_costmap_copy;
    const size_t map_size = static_cast<size_t>(nx) * static_cast<size_t>(ny);
    if (!query->copyValues(query_costmap_copy) || query_costmap_copy.size() != map_size) {
      RCLCPP_ERROR(logger_,
        "%s Astar failed to copy map values: copied=%zu expected=%zu",
        failure_source.c_str(),
        query_costmap_copy.size(),
        map_size);
      return false;
    }
    astar_->setCostmap(query_costmap_copy.data(), true, allow_unknown_);

    int max_total_cycles = static_cast<int>(nx * ny) * 9999;
    int cycles_per_step = std::max(static_cast<int>(nx * ny / 20), static_cast<int>(nx + ny));
    while (max_total_cycles > 0) {
      if (cancel_checker && cancel_checker()) {
        return false;
      }
      if (!astar_->propNavFnAstar(cycles_per_step, cancel_checker)) {
        break;
      }
      max_total_cycles -= cycles_per_step;
    }

    if (!astar_->calcPath(nx * ny / 2) || astar_->getPathLen() < 2) {
      RCLCPP_ERROR(logger_, "%s Astar failed to find path. See endpoint diagnostics below.", failure_source.c_str());
      if (raw_mx_start != mx_start || raw_my_start != my_start) {
        logCellDiagnostics(
          logger_, query, failure_source, "start(raw-before-projection)", raw_mx_start, raw_my_start, allow_unknown_);
      }
      logCellDiagnostics(logger_, query, failure_source, "start(used)", mx_start, my_start, allow_unknown_);
      logCellDiagnostics(logger_, query, failure_source, "goal", mx_goal, my_goal, allow_unknown_);
      return false;
    }

    float * path_x = astar_->getPathX();
    float * path_y = astar_->getPathY();
    const int len = astar_->getPathLen();

    latest_global_path.clear();
    latest_global_path.reserve(len);
    plan.poses.reserve(len);

    for (int i = 0; i < len; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = plan.header;

      double path_wx = 0.0;
      double path_wy = 0.0;
      query->mapToWorld(
        static_cast<unsigned int>(path_x[i]), static_cast<unsigned int>(path_y[i]), path_wx, path_wy);

      pose.pose.position.x = path_wx;
      pose.pose.position.y = path_wy;
      pose.pose.position.z = 0.0;
      pose.pose.orientation.w = 1.0;
      latest_global_path.push_back(pose);
      plan.poses.push_back(pose);
    }
  }

  if (!plan.poses.empty()) {
    plan.poses.back().pose.position.x = goal.position.x;
    plan.poses.back().pose.position.y = goal.position.y;
    plan.poses.back().pose.position.z = goal.position.z;
    plan.poses.back().pose.orientation = goal.orientation;
    latest_global_path.back().pose.position.x = goal.position.x;
    latest_global_path.back().pose.position.y = goal.position.y;
    latest_global_path.back().pose.position.z = goal.position.z;
    latest_global_path.back().pose.orientation = goal.orientation;
    applySoftClearancePush(query, plan, latest_global_path, 0.62, 0.45);
  }

  return !plan.poses.empty();
}

}  // namespace minco_planner
