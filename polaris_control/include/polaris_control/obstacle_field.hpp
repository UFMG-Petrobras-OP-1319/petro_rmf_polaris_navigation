// Obstacle-avoidance vector field over a set of obstacle points.
//
// Extends the single-point circumnavigation field of Nunes et al. (2022),
// "Vector field for curve tracking with obstacle avoidance", to a point set:
// the distance to the single closest point is replaced by a smooth soft-min
// distance over every relevant point, so the robot contours the outline of
// walls, shelves and groups of obstacles, and the field does not jump when the
// nearest obstacle changes. Pure C++17 without ROS so it can be unit-tested and
// simulated in a closed loop.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

namespace polaris_control
{
namespace obstacle_field
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline Vec2 operator+(Vec2 a, Vec2 b) {return {a.x + b.x, a.y + b.y};}
inline Vec2 operator-(Vec2 a, Vec2 b) {return {a.x - b.x, a.y - b.y};}
inline Vec2 operator*(double k, Vec2 a) {return {k * a.x, k * a.y};}
inline double dot(Vec2 a, Vec2 b) {return a.x * b.x + a.y * b.y;}
inline double cross(Vec2 a, Vec2 b) {return a.x * b.y - a.y * b.x;}
inline double norm(Vec2 a) {return std::hypot(a.x, a.y);}
// Counter-clockwise perpendicular.
inline Vec2 perp(Vec2 a) {return {-a.y, a.x};}
inline Vec2 unit(Vec2 a)
{
  const double n = norm(a);
  return n > 1e-9 ? (1.0 / n) * a : Vec2{0.0, 0.0};
}

// 0 below e0, 1 above e1, C1-smooth in between.
inline double smoothstep(double e0, double e1, double x)
{
  if (e1 <= e0) {
    return x < e0 ? 0.0 : 1.0;
  }
  const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

struct FieldParams
{
  double speed_ref{0.2};
  double convergence_gain{4.0};
  // Distances from the evaluation point (the controlled point) to obstacle
  // points: circumnavigation radius, full-avoidance and blending limits.
  double lambda{0.6};
  double switch_dist{0.8};
  double switch_dist_outer{1.1};
  // Soft-min sharpness (1/m). Higher follows the true minimum more closely;
  // lower blends neighbouring obstacles more smoothly.
  double softmin_beta{30.0};
  // A point blocks the robot when it lies within corridor_half_width of the
  // path ahead or of the robot's heading ray. The weight ramps from 1 at
  // corridor_half_width - gate_ramp to 0 at corridor_half_width.
  double corridor_half_width{0.30};
  double gate_ramp{0.02};
  // Points closer than this belong to the same object for gating.
  double link_distance{0.2};
  // How far ahead of the heading a point counts as blocking on its own
  // (from the evaluation point).
  double heading_reach{0.35};
  // While detouring (and side_memory_time after), the robot is off its
  // planned path, so the narrow-passage allowance does not apply: motion
  // toward anything closer than detour_clearance is removed, fully at
  // detour_stop (distances from the evaluation point).
  double detour_clearance{0.50};
  double detour_stop{0.36};
  // How long a blocking point is remembered after it was last confirmed, the
  // grid used to store it, and how long the last circulation side is reused
  // when avoidance restarts.
  double memory_time{4.0};
  double cell_size{0.05};
  double side_memory_time{3.0};
  // The side is reused only for the same object: its closest blocking point
  // within side_memory_radius of where avoidance last ended. 0 reuses it for
  // whatever is met next (the old behaviour).
  double side_memory_radius{0.0};
  // How long after avoidance ends the side barrier (detour_clearance) stays
  // on. Negative: side_memory_time.
  double detour_barrier_time{-1.0};
  // Avoidance fades out as the path field turns away from the obstacle:
  // fully off once cos(angle) >= 0, fully on below -exit_ramp.
  double exit_ramp{0.2};
  // Below this |cos| between the path field and the circulation tangent the
  // obstacle is head-on and the freer side is chosen instead.
  double head_on_threshold{0.25};
};

struct GovernorParams
{
  bool enabled{false};
  // Corridor half-width checked along the heading and the body's front/back
  // extent from its center.
  double half_width{0.30};
  double body_extent{0.32};
  // Gap (from the body) where the speed toward an obstacle reaches zero and
  // where it starts being reduced.
  double stop_gap{0.08};
  double caution_gap{0.45};
};

// Keep one point per grid cell so dense surfaces do not dominate the soft-min.
inline std::vector<Vec2> downsample(const std::vector<Vec2> & points, double cell)
{
  if (cell <= 0.0) {
    return points;
  }
  std::unordered_set<std::uint64_t> seen;
  std::vector<Vec2> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    const auto ix = static_cast<std::int32_t>(std::floor(p.x / cell));
    const auto iy = static_cast<std::int32_t>(std::floor(p.y / cell));
    const std::uint64_t key =
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
      static_cast<std::uint32_t>(iy);
    if (seen.insert(key).second) {
      out.push_back(p);
    }
  }
  return out;
}

inline double distanceToSegment(Vec2 q, Vec2 a, Vec2 b)
{
  const Vec2 ab = b - a;
  const double len2 = dot(ab, ab);
  const double t = len2 > 1e-12 ? std::clamp(dot(q - a, ab) / len2, 0.0, 1.0) : 0.0;
  return norm(q - (a + t * ab));
}

inline double distanceToPolyline(Vec2 q, const std::vector<Vec2> & poly)
{
  if (poly.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (poly.size() == 1) {
    return norm(q - poly.front());
  }
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    best = std::min(best, distanceToSegment(q, poly[i], poly[i + 1]));
  }
  return best;
}

// Path points from start up to `lookahead` meters ahead (wrapping on closed paths).
inline std::vector<Vec2> pathAhead(
  const std::vector<Vec2> & path, size_t start, double lookahead, bool closed)
{
  std::vector<Vec2> out;
  const size_t n = path.size();
  if (n == 0 || start >= n) {
    return out;
  }
  out.push_back(path[start]);
  double travelled = 0.0;
  size_t i = start;
  for (size_t steps = 1; steps < n && travelled < lookahead; ++steps) {
    size_t next = i + 1;
    if (next >= n) {
      if (!closed) {
        break;
      }
      next = 0;
    }
    travelled += norm(path[next] - path[i]);
    out.push_back(path[next]);
    i = next;
  }
  return out;
}

// 1 when a lateral offset certainly hits the robot's corridor, 0 when it clears it.
inline double lateralGate(double lateral, const FieldParams & fp)
{
  return 1.0 - smoothstep(fp.corridor_half_width - fp.gate_ramp, fp.corridor_half_width, lateral);
}

struct Gates
{
  // Objects that block the path ahead: seeded by points near the path or next
  // to remembered blocking points, spread over each connected object.
  std::vector<double> object;
  // object, plus points straight ahead of the robot's heading at short range.
  std::vector<double> combined;
};

// Weight of each point. Only the path decides which objects block: a blocking
// part makes its whole object blocking (spread through gaps shorter than
// link_distance, which the robot cannot use anyway), so a box is contoured as
// a whole even where its sides run parallel to the robot. `remembered` are
// blocking points from recent cycles, so an object stays the obstacle while
// its blocking faces drop out of view behind it. The heading check is local:
// it covers what is right in front of the robot and does not spread, so a
// wall the robot merely points at while rejoining the path is not latched.
inline Gates blockingGates(
  Vec2 p, Vec2 heading, const std::vector<Vec2> & points,
  const std::vector<Vec2> & path_ahead, const FieldParams & fp,
  const std::vector<Vec2> & remembered = {})
{
  Gates g;
  g.object.assign(points.size(), 0.0);
  g.combined.assign(points.size(), 0.0);
  const double link2 = fp.link_distance * fp.link_distance;
  for (size_t i = 0; i < points.size(); ++i) {
    double gate = lateralGate(distanceToPolyline(points[i], path_ahead), fp);
    for (const auto & m : remembered) {
      if (gate >= 1.0) {
        break;
      }
      const Vec2 dm = points[i] - m;
      if (dot(dm, dm) <= link2) {
        gate = 1.0;
      }
    }
    g.object[i] = gate;
  }
  if (fp.link_distance > 0.0) {
    // Only clearly blocking parts spread (smoothly cut below 0.3..0.7), so a
    // faint weight at a gate's edge does not mark a whole wall.
    std::vector<double> spread(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      spread[i] = g.object[i] * smoothstep(0.3, 0.7, g.object[i]);
    }
    std::vector<size_t> order(points.size());
    for (size_t i = 0; i < order.size(); ++i) {order[i] = i;}
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {return spread[a] > spread[b];});
    std::vector<size_t> stack;
    for (size_t seed : order) {
      if (spread[seed] <= 1e-6) {
        break;
      }
      stack.assign(1, seed);
      while (!stack.empty()) {
        const size_t i = stack.back();
        stack.pop_back();
        for (size_t j = 0; j < points.size(); ++j) {
          const Vec2 dj = points[j] - points[i];
          if (spread[j] < spread[i] && dot(dj, dj) <= link2) {
            spread[j] = spread[i];
            stack.push_back(j);
          }
        }
      }
    }
    for (size_t i = 0; i < points.size(); ++i) {
      g.object[i] = std::max(g.object[i], spread[i]);
    }
  }
  for (size_t i = 0; i < points.size(); ++i) {
    const Vec2 rel = points[i] - p;
    const double ahead = dot(rel, heading);
    const double g_head = lateralGate(std::abs(cross(heading, rel)), fp) *
      smoothstep(-fp.gate_ramp, 0.0, ahead) *
      (1.0 - smoothstep(fp.heading_reach - fp.gate_ramp, fp.heading_reach, ahead));
    g.combined[i] = std::max(g.object[i], g_head);
  }
  return g;
}

struct SoftMin
{
  bool valid{false};
  double distance{std::numeric_limits<double>::infinity()};
  Vec2 direction{};       // unit, from the obstacles toward p
  double gradient_norm{0.0};
  Vec2 nearest{};         // closest gated point
};

// D = -(1/beta) log sum_i g_i exp(-beta d_i); grad D = sum_i w_i n_i.
// Never larger than the closest gated distance (conservative).
inline SoftMin softMinDistance(
  Vec2 p, const std::vector<Vec2> & points, const std::vector<double> & gates, double beta)
{
  SoftMin out;
  double d_min = std::numeric_limits<double>::infinity();
  size_t i_min = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    if (gates[i] > 1e-6) {
      const double d = norm(p - points[i]);
      if (d < d_min) {
        d_min = d;
        i_min = i;
      }
    }
  }
  if (!std::isfinite(d_min)) {
    return out;
  }
  double sum = 0.0;
  Vec2 grad{};
  for (size_t i = 0; i < points.size(); ++i) {
    if (gates[i] <= 1e-6) {
      continue;
    }
    const Vec2 rel = p - points[i];
    const double d = norm(rel);
    const double w = gates[i] * std::exp(-beta * (d - d_min));
    sum += w;
    if (d > 1e-9) {
      grad = grad + (w / d) * rel;
    }
  }
  grad = (1.0 / sum) * grad;
  out.valid = true;
  out.distance = d_min - std::log(sum) / beta;
  out.gradient_norm = norm(grad);
  // Obstacles on opposite sides cancel the gradient; fall back to the nearest
  // point so the direction stays defined.
  out.direction = out.gradient_norm > 0.2 ? unit(grad) : unit(p - points[i_min]);
  out.nearest = points[i_min];
  return out;
}

// +1 counter-clockwise, -1 clockwise around the obstacle.
inline int chooseCirculation(
  Vec2 p, Vec2 away, Vec2 phi_unit, const std::vector<Vec2> & points, const FieldParams & fp)
{
  const Vec2 t = perp(away);
  const double along = dot(t, phi_unit);
  if (std::abs(along) >= fp.head_on_threshold) {
    return along > 0.0 ? 1 : -1;
  }
  // Head-on: go to the side with less nearby clutter.
  double left = 0.0, right = 0.0;
  for (const auto & q : points) {
    const Vec2 rel = q - p;
    const double d = norm(rel);
    if (d < 1e-6 || d > 2.0 * fp.switch_dist_outer) {
      continue;
    }
    const double side = dot(rel, t) / d;
    const double w = std::exp(-d / std::max(fp.lambda, 1e-3));
    if (side > 0.0) {
      left += w * side;
    } else {
      right -= w * side;
    }
  }
  if (std::abs(left - right) > 1e-9) {
    return left < right ? 1 : -1;
  }
  return along >= 0.0 ? 1 : -1;
}

// Circumnavigation field (Psi) about the soft-min level set D = lambda.
inline Vec2 circulationField(const SoftMin & sm, int circulation, const FieldParams & fp)
{
  const double d_lambda = sm.distance - fp.lambda;
  const double s = std::abs(d_lambda) / std::sqrt(2.0);
  const double G = -(2.0 / M_PI) * std::atan(fp.convergence_gain * s);
  const double H = std::sqrt(std::max(0.0, 1.0 - G * G));
  const Vec2 grad = (d_lambda >= 0.0 ? 1.0 : -1.0) * sm.direction;
  const Vec2 tangent = static_cast<double>(circulation) * perp(sm.direction);
  return fp.speed_ref * (G * grad + H * tangent);
}

struct AvoidanceState
{
  int circulation{0};   // 0 while not avoiding
  int last_circulation{0};
  double last_exit_time{-1e9};
  // Closest blocking point of the object being (or last) avoided.
  Vec2 anchor{};
  bool has_anchor{false};
  // Blocking points of recent cycles and when each was last confirmed.
  std::vector<Vec2> memory;
  std::vector<double> memory_time;

  void reset() {*this = AvoidanceState{};}
};

// Keep recent blocking points (one per cell), refreshing those seen again.
inline void rememberBlocking(
  AvoidanceState & state, const std::vector<Vec2> & points, const std::vector<double> & gates,
  double now, const FieldParams & fp)
{
  std::vector<Vec2> pts;
  std::vector<double> times;
  for (size_t i = 0; i < points.size(); ++i) {
    if (gates[i] >= 0.5) {
      pts.push_back(points[i]);
      times.push_back(now);
    }
  }
  for (size_t i = 0; i < state.memory.size(); ++i) {
    if (now - state.memory_time[i] <= fp.memory_time) {
      pts.push_back(state.memory[i]);
      times.push_back(state.memory_time[i]);
    }
  }
  // Newest first, so downsampling keeps the freshest point of each cell.
  std::unordered_set<std::uint64_t> seen;
  state.memory.clear();
  state.memory_time.clear();
  const double cell = std::max(fp.cell_size, 1e-3);
  for (size_t i = 0; i < pts.size(); ++i) {
    const auto ix = static_cast<std::int32_t>(std::floor(pts[i].x / cell));
    const auto iy = static_cast<std::int32_t>(std::floor(pts[i].y / cell));
    const std::uint64_t key =
      (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
      static_cast<std::uint32_t>(iy);
    if (seen.insert(key).second) {
      state.memory.push_back(pts[i]);
      state.memory_time.push_back(times[i]);
    }
  }
}

// Remove the part of `field` that moves p toward points closer than
// detour_clearance: obstacles beside the detour are kept off without being
// circulated (which could ask for the opposite side).
inline void sideBarrier(Vec2 & field, Vec2 p, const std::vector<Vec2> & points, const FieldParams & fp)
{
  std::vector<double> near(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    near[i] = 1.0 - smoothstep(fp.detour_clearance - fp.gate_ramp, fp.detour_clearance, norm(points[i] - p));
  }
  const SoftMin sm = softMinDistance(p, points, near, fp.softmin_beta);
  if (!sm.valid) {
    return;
  }
  const double toward = -dot(field, sm.direction);
  if (toward > 0.0) {
    const double keep = smoothstep(fp.detour_stop, fp.detour_clearance, sm.distance);
    field = field + ((1.0 - keep) * toward) * sm.direction;
  }
}

struct AvoidanceOutput
{
  Vec2 field{};
  double theta{1.0};      // 1 = pure path following, 0 = pure avoidance
  double distance{std::numeric_limits<double>::infinity()};
  int circulation{0};
  bool entered{false};
  bool exited{false};
};

// Blend the path field phi with the obstacle field. p: evaluation point;
// heading: unit robot heading; points: obstacles in the same frame as p;
// path_ahead: polyline of the reference path ahead of the robot; now: seconds
// on any monotonic clock.
inline AvoidanceOutput blendAvoidance(
  Vec2 p, Vec2 heading, Vec2 phi, const std::vector<Vec2> & points,
  const std::vector<Vec2> & path_ahead, const FieldParams & fp, AvoidanceState & state,
  double now)
{
  AvoidanceOutput out;
  out.field = phi;
  const Vec2 phi_unit = unit(phi);
  const Gates gates = blockingGates(p, heading, points, path_ahead, fp, state.memory);
  rememberBlocking(state, points, gates.object, now, fp);
  const SoftMin sm = softMinDistance(p, points, gates.combined, fp.softmin_beta);

  double theta = 1.0;
  if (sm.valid) {
    out.distance = sm.distance;
    const double span = std::max(fp.switch_dist_outer - fp.switch_dist, 1e-6);
    const double theta_dist = std::clamp((sm.distance - fp.switch_dist) / span, 0.0, 1.0);
    const double approach = dot(sm.direction, phi_unit);   // < 0: phi moves toward it
    const double theta_dir = std::clamp(1.0 + approach / std::max(fp.exit_ramp, 1e-6), 0.0, 1.0);
    theta = std::max(theta_dist, theta_dir);
  }

  if (theta >= 1.0) {
    if (state.circulation != 0) {
      out.exited = true;
      state.last_circulation = state.circulation;
      state.last_exit_time = now;
    }
    state.circulation = 0;
    out.theta = 1.0;
    const double barrier_time =
      fp.detour_barrier_time >= 0.0 ? fp.detour_barrier_time : fp.side_memory_time;
    if (now - state.last_exit_time <= barrier_time) {
      sideBarrier(out.field, p, points, fp);
    }
    return out;
  }

  if (state.circulation == 0) {
    // Going back to the same object soon after leaving it: keep the side, so
    // the robot does not turn around halfway or swap sides at every re-entry.
    const bool recent = state.last_circulation != 0 &&
      now - state.last_exit_time <= fp.side_memory_time;
    const bool same_object = fp.side_memory_radius <= 0.0 ||
      (state.has_anchor && norm(sm.nearest - state.anchor) <= fp.side_memory_radius);
    state.circulation = (recent && same_object) ?
      state.last_circulation : chooseCirculation(p, sm.direction, phi_unit, points, fp);
    out.entered = true;
  }
  state.anchor = sm.nearest;
  state.has_anchor = true;
  out.circulation = state.circulation;
  out.theta = theta;

  const Vec2 psi = circulationField(sm, state.circulation, fp);
  Vec2 blended = theta * phi + (1.0 - theta) * psi;
  // A blend of two unit-speed fields is slower; restore the speed, and use the
  // obstacle field alone where they nearly cancel.
  const double n = norm(blended);
  blended = n > 0.2 * fp.speed_ref ? (fp.speed_ref / n) * blended : psi;
  sideBarrier(blended, p, points, fp);
  out.field = blended;
  return out;
}

// Free gap along +dir from a body of half-length body_extent centered at c.
inline double gapAlong(
  Vec2 c, Vec2 dir, const std::vector<Vec2> & points, double half_width, double body_extent)
{
  double gap = std::numeric_limits<double>::infinity();
  for (const auto & q : points) {
    const Vec2 rel = q - c;
    const double ahead = dot(rel, dir);
    if (ahead <= 0.0 || std::abs(cross(dir, rel)) > half_width) {
      continue;
    }
    gap = std::min(gap, ahead - body_extent);
  }
  return gap;
}

// Reduce only the component of the field along the heading (the robot's actual
// forward/backward speed) as the gap in that direction shrinks. The lateral
// component, which turns the robot, is left untouched so it can still steer
// away. Returns the scale applied to the along-heading component.
inline double governHeading(
  Vec2 & field, Vec2 center, Vec2 heading, const std::vector<Vec2> & points,
  const GovernorParams & gp)
{
  if (!gp.enabled) {
    return 1.0;
  }
  const double along = dot(field, heading);
  if (std::abs(along) < 1e-9) {
    return 1.0;
  }
  const Vec2 dir = along > 0.0 ? heading : -1.0 * heading;
  const double gap = gapAlong(center, dir, points, gp.half_width, gp.body_extent);
  const double span = std::max(gp.caution_gap - gp.stop_gap, 1e-6);
  const double scale = std::clamp((gap - gp.stop_gap) / span, 0.0, 1.0);
  field = field - ((1.0 - scale) * along) * heading;
  return scale;
}

// navigation_status of the point-set controller, most significant first:
// BLOCKED (holding for a blocked path), STOPPED (governor at zero forward speed,
// an obstacle at the stop gap), AVOIDING (deflecting around an obstacle),
// SLOWED (governor limiting forward speed, an obstacle within the caution gap),
// FOLLOWING otherwise.
inline const char * pointSetStatus(bool blocked, double governor_scale, bool avoiding)
{
  if (blocked) {
    return "BLOCKED";
  }
  if (governor_scale <= 0.0) {
    return "STOPPED";
  }
  if (avoiding) {
    return "AVOIDING";
  }
  if (governor_scale < 1.0) {
    return "SLOWED";
  }
  return "FOLLOWING";
}

// Cumulative arc length at each path point.
inline std::vector<double> arcLengths(const std::vector<Vec2> & path)
{
  std::vector<double> s(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i) {
    s[i] = s[i - 1] + norm(path[i] - path[i - 1]);
  }
  return s;
}

// True when an obstacle point lies on the path ahead (within the corridor).
inline bool pathBlocked(
  const std::vector<Vec2> & points, const std::vector<Vec2> & path_ahead, const FieldParams & fp)
{
  for (const auto & q : points) {
    if (lateralGate(distanceToPolyline(q, path_ahead), fp) >= 0.5) {
      return true;
    }
  }
  return false;
}

// Progress along the path (arc length of the closest point). Time without
// min_progress of advance tells a detour that is getting somewhere from a
// robot that is stuck or circling.
class ProgressMonitor
{
public:
  void reset() {initialized_ = false;}

  // s: arc length of the closest path point; length: total path length.
  // Returns the seconds since the last min_progress of advance.
  double update(double s, double length, bool closed, double now, double min_progress)
  {
    if (!initialized_) {
      initialized_ = true;
      last_s_ = s;
      total_ = mark_ = 0.0;
      mark_time_ = now;
      return 0.0;
    }
    double ds = s - last_s_;
    if (closed && length > 0.0) {
      if (ds < -0.5 * length) {ds += length;}
      if (ds > 0.5 * length) {ds -= length;}
    }
    last_s_ = s;
    total_ += ds;
    // Only a new best counts: rocking back and forth is not progress.
    if (total_ - mark_ >= min_progress) {
      mark_ = total_;
      mark_time_ = now;
    }
    return now - mark_time_;
  }

private:
  bool initialized_{false};
  double last_s_{0.0};
  double total_{0.0};
  double mark_{0.0};
  double mark_time_{0.0};
};

struct BlockedParams
{
  bool enabled{false};
  double timeout{20.0};        // s without progress while the path is blocked
  double min_progress{0.10};   // m of new best progress that resets the timer
  double resume_delay{2.0};    // s the path ahead must stay clear to resume
};

// Declares the robot blocked when it makes no progress while an obstacle sits
// on the path ahead; the robot then holds still instead of circling, and
// resumes once the path ahead stays clear for resume_delay.
class BlockedSupervisor
{
public:
  void reset() {blocked_ = false; clear_since_ = -1.0;}
  bool blocked() const {return blocked_;}

  // Returns true while blocked.
  bool update(const BlockedParams & bp, bool path_blocked, double stall_seconds, double now)
  {
    if (!bp.enabled) {
      blocked_ = false;
      return false;
    }
    if (!blocked_) {
      if (path_blocked && stall_seconds >= bp.timeout) {
        blocked_ = true;
        clear_since_ = -1.0;
      }
      return blocked_;
    }
    if (path_blocked) {
      clear_since_ = -1.0;
    } else if (clear_since_ < 0.0) {
      clear_since_ = now;
    } else if (now - clear_since_ >= bp.resume_delay) {
      blocked_ = false;
    }
    return blocked_;
  }

private:
  bool blocked_{false};
  double clear_since_{-1.0};
};

// Path-following field (Phi): converge to the closest path point, flow along
// the tangent. Matches Polaris' original computePathFollowingField.
inline Vec2 pathField(Vec2 p, Vec2 closest, Vec2 tangent, double speed, double gain)
{
  const Vec2 rel = p - closest;
  const double distance = norm(rel);
  const Vec2 grad = (1.0 / (distance + 1e-6)) * rel;
  const double G = -(2.0 / M_PI) * std::atan(gain * distance / std::sqrt(2.0));
  const double H = std::sqrt(1.0 - G * G);
  return speed * (G * grad + H * tangent);
}

}  // namespace obstacle_field
}  // namespace polaris_control
