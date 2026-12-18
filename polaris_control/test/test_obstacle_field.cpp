// Unit and closed-loop scenario tests for the point-set obstacle field.
//
// The closed loop models the Scout Mini as a unicycle driven by the follower's
// feedback linearization (control point 0.15 m ahead, V and omega clipped to
// the hardware limits), a 1-degree planar scan ray-cast against the scenario,
// and the controller's path search. The robot body is the 0.612 x 0.58 m box.
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "polaris_control/obstacle_field.hpp"

namespace of = polaris_control::obstacle_field;
using of::Vec2;

namespace
{

struct Circle {Vec2 c; double r;};
struct Segment {Vec2 a, b;};

struct World
{
  std::vector<Circle> circles;
  std::vector<Segment> segments;

  // Solid axis-aligned box (walls have thickness; a bare segment vanishes
  // when the scan sees it edge-on).
  void box(double x0, double y0, double x1, double y1)
  {
    segments.push_back({{x0, y0}, {x1, y0}});
    segments.push_back({{x1, y0}, {x1, y1}});
    segments.push_back({{x1, y1}, {x0, y1}});
    segments.push_back({{x0, y1}, {x0, y0}});
  }
};

// Distance along a unit ray to the first hit, or +inf.
double rayCast(Vec2 o, Vec2 d, const World & w)
{
  double best = std::numeric_limits<double>::infinity();
  for (const auto & c : w.circles) {
    const Vec2 oc = o - c.c;
    const double b = of::dot(oc, d);
    const double disc = b * b - (of::dot(oc, oc) - c.r * c.r);
    if (disc >= 0.0) {
      const double t = -b - std::sqrt(disc);
      if (t > 0.0) {best = std::min(best, t);}
    }
  }
  for (const auto & s : w.segments) {
    const Vec2 e = s.b - s.a;
    const double den = of::cross(d, e);
    if (std::abs(den) < 1e-12) {continue;}
    const Vec2 ao = s.a - o;
    const double t = of::cross(ao, e) / den;
    const double u = of::cross(ao, d) / den;
    if (t > 0.0 && u >= 0.0 && u <= 1.0) {best = std::min(best, t);}
  }
  return best;
}

double g_scan_noise = 0.0;
of::FieldParams g_fp;
of::GovernorParams g_gp;
std::mt19937 g_rng(7);

std::vector<Vec2> scan(Vec2 o, const World & w, double max_range = 3.0)
{
  std::normal_distribution<double> noise(0.0, 1.0);
  std::vector<Vec2> pts;
  for (int i = 0; i < 360; ++i) {
    const double a = i * M_PI / 180.0;
    const Vec2 d{std::cos(a), std::sin(a)};
    // OF_NOISE=<m> adds scan noise to every scenario (robustness runs).
    static const double env_noise = std::getenv("OF_NOISE") ? std::atof(std::getenv("OF_NOISE")) : 0.0;
    const double sigma = g_scan_noise > 0.0 ? g_scan_noise : env_noise;
    const double r = rayCast(o, d, w) + sigma * noise(g_rng);
    if (r >= 0.1 && r <= max_range) {pts.push_back(o + r * d);}
  }
  return pts;
}

// Smallest gap between the robot box and the world (negative = collision).
double bodyClearance(Vec2 c, double yaw, const World & w)
{
  const double hl = 0.306, hw = 0.29;
  const Vec2 h{std::cos(yaw), std::sin(yaw)}, l = of::perp(h);
  auto boxDist = [&](Vec2 q) {
      const Vec2 rel = q - c;
      const double dx = std::abs(of::dot(rel, h)) - hl;
      const double dy = std::abs(of::dot(rel, l)) - hw;
      return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) +
             std::min(std::max(dx, dy), 0.0);
    };
  double best = std::numeric_limits<double>::infinity();
  for (const auto & ci : w.circles) {
    // Sample the circle outline.
    for (int k = 0; k < 72; ++k) {
      const double a = k * M_PI / 36.0;
      best = std::min(best, boxDist(ci.c + ci.r * Vec2{std::cos(a), std::sin(a)}));
    }
  }
  for (const auto & s : w.segments) {
    const int n = std::max(2, static_cast<int>(of::norm(s.b - s.a) / 0.01));
    for (int k = 0; k <= n; ++k) {
      best = std::min(best, boxDist(s.a + (static_cast<double>(k) / n) * (s.b - s.a)));
    }
  }
  return best;
}

struct SimResult
{
  bool reached{false};
  double min_clearance{std::numeric_limits<double>::infinity()};
  double time{0.0};
  double max_path_error{0.0};
  int entries{0};
  int side_flips{0};
  double max_stall{0.0};        // longest time without path progress
  double blocked_at{-1.0};      // first time the supervisor declared blocked
  bool ended_blocked{false};
  double final_x{0.0};
};

// Follower saturation: true scales V and omega together (keeps the curvature),
// false clips them independently (the old follower).
bool g_preserve_curvature = true;
// Circles disappear at this time (a person walking away), < 0 never.
double g_remove_circles_at = -1.0;

SimResult simulatePath(
  const World & w, const std::vector<Vec2> & corners, double max_time, double start_yaw,
  bool avoid = true);

SimResult simulate(
  const World & w, Vec2 goal, double max_time, Vec2 start = {0.0, 0.0},
  double start_yaw = 0.0, bool avoid = true)
{
  return simulatePath(w, {start, goal}, max_time, start_yaw, avoid);
}

SimResult simulatePath(
  const World & w, const std::vector<Vec2> & corners, double max_time, double start_yaw,
  bool avoid)
{
  of::FieldParams fp = g_fp;
  fp.speed_ref = 0.20;
  fp.convergence_gain = 4.0;
  of::GovernorParams gp = g_gp;
  gp.enabled = true;
  const double d = 0.15, v_max = 0.20, w_max = 1.0, dt = 0.05;

  std::vector<Vec2> path;
  for (size_t c = 0; c + 1 < corners.size(); ++c) {
    const Vec2 a = corners[c], b = corners[c + 1];
    const int n = std::max(1, static_cast<int>(of::norm(b - a) / 0.2));
    for (int i = (c == 0 ? 0 : 1); i <= n; ++i) {
      path.push_back(a + (static_cast<double>(i) / n) * (b - a));
    }
  }
  const Vec2 goal = path.back();

  Vec2 pos = corners.front();
  double yaw = start_yaw;
  size_t idx = 0;
  of::AvoidanceState state;
  const auto arc = of::arcLengths(path);
  of::ProgressMonitor monitor;
  of::BlockedSupervisor supervisor;
  of::BlockedParams bp;
  bp.enabled = avoid;
  SimResult r;
  int last_side = 0;
  for (double t = 0.0; t < max_time; t += dt) {
    // Controller: closest path point in a +-10 window, tangent, path field.
    size_t best = idx;
    double best_d = 1e9;
    for (int k = -10; k <= 10; ++k) {
      const int j = std::clamp(static_cast<int>(idx) + k, 0, static_cast<int>(path.size()) - 1);
      const double dd = of::norm(pos - path[j]);
      if (dd < best_d) {best_d = dd; best = j;}
    }
    idx = best;
    r.max_path_error = std::max(r.max_path_error, best_d);
    const size_t prev = idx > 0 ? idx - 1 : 0;
    const size_t next = std::min(idx + 1, path.size() - 1);
    const Vec2 tangent = of::unit(path[next] - path[prev]);
    Vec2 field = of::pathField(pos, path[idx], tangent, fp.speed_ref, fp.convergence_gain);

    const Vec2 heading{std::cos(yaw), std::sin(yaw)};
    World now_world = w;
    if (g_remove_circles_at >= 0.0 && t >= g_remove_circles_at) {now_world.circles.clear();}
    const auto pts = of::downsample(scan(pos, now_world), 0.05);
    if (avoid) {
      const Vec2 cp = pos + d * heading;
      const auto ahead = of::pathAhead(path, idx, 2.5, false);
      std::vector<double> dbg_g;
      if (std::getenv("OF_TRACE")) {dbg_g = of::blockingGates(cp, heading, pts, ahead, fp, state.memory).combined;}
      const auto out = of::blendAvoidance(cp, heading, field, pts, ahead, fp, state, t);
      if (std::getenv("OF_TRACE")) {
        for (size_t k = 0; k < pts.size(); ++k) {
          if (std::getenv("OF_TRACE_GATES") && dbg_g[k] > 0.01) {std::printf("   g=%.2f (%.2f,%.2f)\n", dbg_g[k], pts[k].x, pts[k].y);}
        }
      }
      if (out.entered) {++r.entries;}
      if (out.circulation != 0 && last_side != 0 && out.circulation != last_side) {
        ++r.side_flips;
      }
      if (out.circulation != 0) {last_side = out.circulation;}
      field = out.field;
      if (std::getenv("OF_TRACE") && (std::getenv("OF_TRACE_ALL") || std::fmod(t, 1.0) < dt)) {
        std::printf("t=%5.1f pos=(%.2f,%.2f) yaw=%5.1f th=%.2f D=%.2f circ=%d idx=%zu f=(%.2f,%.2f)\n",
          t, pos.x, pos.y, yaw * 180 / M_PI, out.theta, out.distance, out.circulation, idx,
          field.x, field.y);
      }
    }
    of::governHeading(field, pos, heading, pts, gp);

    // Blocked supervision: no progress while an obstacle sits on the path.
    const double stall = monitor.update(arc[idx], arc.back(), false, t, bp.min_progress);
    const bool blocked_path = of::pathBlocked(pts, of::pathAhead(path, idx, 2.5, false), fp);
    const bool was_blocked = supervisor.blocked();
    if (supervisor.update(bp, blocked_path, stall, t)) {
      if (r.blocked_at < 0.0) {r.blocked_at = t;}
      field = {0.0, 0.0};
    } else if (was_blocked) {
      monitor.reset();   // resumed: progress counts afresh
    } else {
      r.max_stall = std::max(r.max_stall, stall);
    }

    // Follower: feedback linearization.
    double v = of::dot(field, heading);
    double om = of::dot(field, of::perp(heading)) / d;
    if (g_preserve_curvature) {
      const double k = std::min({1.0, v_max / std::max(std::abs(v), 1e-9),
          w_max / std::max(std::abs(om), 1e-9)});
      v *= k;
      om *= k;
    } else {
      v = std::clamp(v, -v_max, v_max);
      om = std::clamp(om, -w_max, w_max);
    }
    pos = pos + (v * dt) * heading;
    yaw += om * dt;

    r.min_clearance = std::min(r.min_clearance, bodyClearance(pos, yaw, now_world));
    r.time = t;
    r.ended_blocked = supervisor.blocked();
    r.final_x = pos.x;
    if (of::norm(pos - goal) < 0.15) {
      r.reached = true;
      break;
    }
  }
  return r;
}

void report(const std::string & name, const SimResult & r)
{
  std::printf(
    "[scenario] %-28s reached=%d time=%5.1fs min_clearance=%.3fm max_path_err=%.2fm "
    "entries=%d side_flips=%d max_stall=%4.1fs blocked_at=%5.1fs\n",
    name.c_str(), r.reached, r.time, r.min_clearance, r.max_path_error, r.entries,
    r.side_flips, r.max_stall, r.blocked_at);
}

}  // namespace

TEST(SoftMin, SinglePointMatchesEuclidean)
{
  const std::vector<Vec2> pts{{1.0, 0.0}};
  const auto sm = of::softMinDistance({0.0, 0.0}, pts, {1.0}, 30.0);
  ASSERT_TRUE(sm.valid);
  EXPECT_NEAR(sm.distance, 1.0, 1e-9);
  EXPECT_NEAR(sm.direction.x, -1.0, 1e-9);
}

TEST(SoftMin, NeverAboveTrueMinimum)
{
  std::vector<Vec2> pts;
  for (int i = -20; i <= 20; ++i) {pts.push_back({1.0, 0.05 * i});}
  const auto sm = of::softMinDistance({0.0, 0.0}, pts, std::vector<double>(pts.size(), 1.0), 30.0);
  EXPECT_LE(sm.distance, 1.0);
  EXPECT_GT(sm.distance, 0.85);   // bounded conservatism on a wall
  EXPECT_NEAR(sm.direction.x, -1.0, 1e-6);
}

TEST(SoftMin, UngatedPointsIgnored)
{
  const std::vector<Vec2> pts{{0.5, 0.0}, {2.0, 0.0}};
  const auto sm = of::softMinDistance({0.0, 0.0}, pts, {0.0, 1.0}, 30.0);
  EXPECT_NEAR(sm.distance, 2.0, 1e-9);
  const auto none = of::softMinDistance({0.0, 0.0}, pts, {0.0, 0.0}, 30.0);
  EXPECT_FALSE(none.valid);
}

TEST(Gates, DoorJambsBesideCenteredPathDoNotBlock)
{
  of::FieldParams fp;
  const std::vector<Vec2> path{{0.0, 0.0}, {5.0, 0.0}};
  const std::vector<Vec2> pts{{2.0, 0.325}, {2.0, -0.325}, {2.0, 0.0}};
  const auto g = of::blockingGates({0.0, 0.0}, {1.0, 0.0}, pts, path, fp).combined;
  EXPECT_DOUBLE_EQ(g[0], 0.0);
  EXPECT_DOUBLE_EQ(g[1], 0.0);
  EXPECT_DOUBLE_EQ(g[2], 1.0);
}

TEST(Circulation, HeadOnPicksFreerSide)
{
  of::FieldParams fp;
  // Obstacle straight ahead, clutter on the left (+y).
  const std::vector<Vec2> pts{{1.0, 0.0}, {0.5, 0.8}, {0.8, 0.8}};
  const int c = of::chooseCirculation({0.0, 0.0}, {-1.0, 0.0}, {1.0, 0.0}, pts, fp);
  // Counter-clockwise about the obstacle from the -x side moves toward -y.
  EXPECT_EQ(c, 1);
}

// Re-entering avoidance near where it last ended keeps the side even where a
// fresh choice would pick the other one; a different object is chosen afresh.
TEST(Circulation, SideMemoryIsPerObject)
{
  of::FieldParams fp;
  fp.side_memory_time = 8.0;
  fp.side_memory_radius = 0.5;
  const std::vector<Vec2> path{{0.0, 0.0}, {5.0, 0.0}};
  // Obstacle on the path just ahead, clutter on the left (+y): a fresh choice
  // is counter-clockwise (+1, toward -y), as in HeadOnPicksFreerSide.
  const std::vector<Vec2> pts{{0.5, 0.0}, {0.3, 0.8}, {0.6, 0.8}};
  const auto enter = [&](Vec2 anchor) {
      of::AvoidanceState st;
      st.last_circulation = -1;
      st.last_exit_time = 9.0;
      st.anchor = anchor;
      st.has_anchor = true;
      return of::blendAvoidance({0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}, pts, path, fp, st, 10.0);
    };
  const auto same = enter({0.55, 0.05});
  ASSERT_TRUE(same.entered);
  EXPECT_EQ(same.circulation, -1);
  const auto other = enter({0.5, 0.76});   // e.g. the opposite door jamb
  ASSERT_TRUE(other.entered);
  EXPECT_EQ(other.circulation, 1);
  fp.side_memory_radius = 0.0;             // old behaviour: reuse for anything
  EXPECT_EQ(enter({3.0, 3.0}).circulation, -1);
}

TEST(Governor, StopsTowardObstacleButKeepsSteering)
{
  of::GovernorParams gp;
  gp.enabled = true;
  Vec2 field{0.2, 0.1};
  const std::vector<Vec2> pts{{0.35, 0.0}};   // gap 0.03 < stop_gap
  const double s = of::governHeading(field, {0.0, 0.0}, {1.0, 0.0}, pts, gp);
  EXPECT_DOUBLE_EQ(s, 0.0);
  EXPECT_DOUBLE_EQ(field.x, 0.0);
  EXPECT_DOUBLE_EQ(field.y, 0.1);
}

TEST(Scenario, PillarOnPath)
{
  World w;
  w.circles.push_back({{3.0, 0.0}, 0.15});
  const auto r = simulate(w, {7.0, 0.0}, 120.0);
  report("pillar on path", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
  EXPECT_EQ(r.side_flips, 0);
}

TEST(Scenario, PillarSlightlyOffPath)
{
  World w;
  w.circles.push_back({{3.0, 0.25}, 0.15});
  const auto r = simulate(w, {7.0, 0.0}, 120.0);
  report("pillar 0.25 m off path", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, BoxAcrossPath)
{
  World w;   // 0.4 x 1.2 m box across the path
  w.segments = {{{3.0, -0.6}, {3.0, 0.6}}, {{3.0, 0.6}, {3.4, 0.6}},
    {{3.4, 0.6}, {3.4, -0.6}}, {{3.4, -0.6}, {3.0, -0.6}}};
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  report("box 1.2 m across path", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, Doorway65cm)
{
  World w;
  w.segments = {{{4.0, 0.325}, {4.0, 3.0}}, {{4.0, -0.325}, {4.0, -3.0}},
    {{4.1, 0.325}, {4.1, 3.0}}, {{4.1, -0.325}, {4.1, -3.0}},
    {{4.0, 0.325}, {4.1, 0.325}}, {{4.0, -0.325}, {4.1, -0.325}}};
  const auto r = simulate(w, {7.0, 0.0}, 120.0);
  report("doorway 0.65 m", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.0);
}

TEST(Scenario, CorridorDoesNotTriggerAvoidance)
{
  World w;
  w.segments = {{{0.5, 0.5}, {7.0, 0.5}}, {{0.5, -0.5}, {7.0, -0.5}}};
  const auto r = simulate(w, {7.0, 0.0}, 120.0);
  report("corridor 1.0 m", r);
  EXPECT_TRUE(r.reached);
  EXPECT_EQ(r.entries, 0);
}

TEST(Scenario, ImpassableGapGoesAroundBoth)
{
  World w;   // two pillars leaving a 0.5 m gap on the path
  w.circles = {{{3.0, 0.4}, 0.15}, {{3.0, -0.4}, 0.15}};
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  report("0.5 m gap between pillars", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, WallAlongsidePathCuttingIn)
{
  World w;   // wall that steps 0.2 m into the path for 1.5 m
  w.segments = {{{2.5, -0.2}, {4.0, -0.2}}, {{2.5, -0.2}, {2.5, -2.0}},
    {{4.0, -0.2}, {4.0, -2.0}}};
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  report("wall step into path", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, LongBlockingWallNeverCollides)
{
  World w;
  w.segments = {{{3.0, -2.5}, {3.0, 2.5}}};
  const auto r = simulate(w, {7.0, 0.0}, 200.0);
  report("long blocking wall", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_GT(r.min_clearance, 0.05);
}

TEST(Scenario, BaselineWithoutAvoidanceCollides)
{
  World w;
  w.circles.push_back({{3.0, 0.0}, 0.15});
  const auto r = simulate(w, {7.0, 0.0}, 60.0, {0.0, 0.0}, 0.0, false);
  report("baseline: no avoidance", r);
  // Governor alone stops before the pillar instead of hitting it.
  EXPECT_GT(r.min_clearance, 0.0);
  EXPECT_FALSE(r.reached);
}

TEST(Scenario, PillarInsideWideCorridor)
{
  World w;   // 2.4 m corridor with a pillar on the centerline
  w.box(0.5, 1.2, 7.0, 1.3);
  w.box(0.5, -1.3, 7.0, -1.2);
  w.circles.push_back({{3.5, 0.0}, 0.1});
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  report("pillar in 2.4 m corridor", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, PillarInsideNarrowCorridorNeverCollides)
{
  // 1.6 m corridor: 0.7 m beside the pillar, less than lambda allows. The
  // robot holds beside the pillar without touching anything; passing needs a
  // smaller lambda. (With 2-3 cm scan noise the closest approach is ~3 cm.)
  World w;
  w.box(0.5, 0.8, 7.0, 0.9);
  w.box(0.5, -0.9, 7.0, -0.8);
  w.circles.push_back({{3.5, 0.0}, 0.1});
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  report("pillar in 1.6 m corridor", r);
  EXPECT_GT(r.min_clearance, 0.0);
  // Declared blocked instead of circling, and holds still.
  EXPECT_GT(r.blocked_at, 0.0);
  EXPECT_TRUE(r.ended_blocked);
}

TEST(Scenario, ThinPole)
{
  World w;
  w.circles.push_back({{3.0, 0.05}, 0.025});
  const auto r = simulate(w, {7.0, 0.0}, 120.0);
  report("thin pole 5 cm", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.10);
}

TEST(Scenario, NoisyScanPillarAndDoor)
{
  // 2 cm scan noise: pillar, then a 0.75 m door with 10 cm thick frames.
  g_rng.seed(7);
  g_scan_noise = 0.02;
  World w;
  w.circles.push_back({{2.5, 0.0}, 0.15});
  w.box(5.0, 0.375, 5.1, 3.0);
  w.box(5.0, -3.0, 5.1, -0.375);
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  g_scan_noise = 0.0;
  report("noisy: pillar then 0.75 door", r);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.0);
  EXPECT_EQ(r.side_flips, 0);
}

TEST(Scenario, NoisyNarrowDoorStopsSafely)
{
  // 0.65 m with 2 cm noise is within the noise of the robot's 0.58 m width:
  // the robot may refuse it, but must never touch it.
  g_rng.seed(3);
  g_scan_noise = 0.02;
  World w;
  w.box(4.0, 0.325, 4.1, 3.0);
  w.box(4.0, -3.0, 4.1, -0.325);
  const auto r = simulate(w, {7.0, 0.0}, 90.0);
  g_scan_noise = 0.0;
  report("noisy: 0.65 door", r);
  EXPECT_GT(r.min_clearance, 0.0);
}

TEST(Scenario, DoorRightAfterTurn)
{
  World w;   // turn 90 degrees 1 m before a 0.65 m door
  w.segments = {{{3.0 - 3.0, 4.0}, {3.0 - 0.325, 4.0}}, {{3.0 + 0.325, 4.0}, {6.0, 4.0}}};
  const auto r = simulatePath(w, {{0.0, 0.0}, {3.0, 0.0}, {3.0, 3.0}, {3.0, 6.0}}, 150.0, 0.0);
  report("door 1 m after a 90 deg turn", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.0);
}

TEST(Scenario, UTrapNeverCollides)
{
  World w;   // U open toward the robot, path through its back wall
  w.box(3.0, -1.1, 4.1, -1.0);
  w.box(4.0, -1.0, 4.1, 1.0);
  w.box(3.0, 1.0, 4.1, 1.1);
  const auto r = simulate(w, {7.0, 0.0}, 200.0);
  report("U trap (local minimum)", r);
  EXPECT_LT(r.blocked_at, 0.0);   // a detour that gets somewhere is not blocked
  EXPECT_GT(r.min_clearance, 0.05);
}

TEST(Sweep, DoorWidthUnderNoise)
{
  if (!std::getenv("OF_SWEEP")) {GTEST_SKIP();}
  for (double chw : {0.30, 0.31, 0.32}) {
    for (double width : {0.65, 0.70, 0.75, 0.80}) {
      int passed = 0, collided = 0;
      double worst = 1e9;
      for (int seed = 0; seed < 10; ++seed) {
        g_rng.seed(seed);
        g_scan_noise = 0.02;
        g_fp = of::FieldParams{};
        g_fp.corridor_half_width = chw;
        g_gp = of::GovernorParams{};
        g_gp.half_width = chw;
        World w;
        const double h = width / 2.0;
        w.box(4.0, h, 4.1, 3.0);
        w.box(4.0, -3.0, 4.1, -h);
        const auto r = simulate(w, {7.0, 0.0}, 90.0);
        passed += r.reached;
        collided += r.min_clearance < 0.0;
        worst = std::min(worst, r.min_clearance);
      }
      std::printf("[sweep] corridor_half_width=%.2f door=%.2f passed=%d/10 collided=%d worst=%.3f\n",
        chw, width, passed, collided, worst);
    }
  }
  g_scan_noise = 0.0;
  g_fp = of::FieldParams{};
  g_gp = of::GovernorParams{};
}

TEST(Scenario, BlockedThenResumesWhenObstacleLeaves)
{
  // Impassable pillar in a 1.6 m corridor that leaves at t = 80 s.
  World w;
  w.box(0.5, 0.8, 7.0, 0.9);
  w.box(0.5, -0.9, 7.0, -0.8);
  w.circles.push_back({{3.5, 0.0}, 0.1});
  g_remove_circles_at = 80.0;
  const auto r = simulate(w, {7.0, 0.0}, 150.0);
  g_remove_circles_at = -1.0;
  report("blocked, obstacle leaves", r);
  EXPECT_GT(r.blocked_at, 0.0);
  EXPECT_LT(r.blocked_at, 80.0);
  EXPECT_TRUE(r.reached);
  EXPECT_GT(r.min_clearance, 0.0);
}

TEST(Progress, OnlyNewBestCounts)
{
  of::ProgressMonitor m;
  EXPECT_DOUBLE_EQ(m.update(0.0, 10.0, false, 0.0, 0.1), 0.0);
  EXPECT_DOUBLE_EQ(m.update(0.5, 10.0, false, 1.0, 0.1), 0.0);   // progress
  EXPECT_DOUBLE_EQ(m.update(0.2, 10.0, false, 2.0, 0.1), 1.0);   // backwards
  EXPECT_DOUBLE_EQ(m.update(0.55, 10.0, false, 3.0, 0.1), 2.0);  // not past best + 0.1
  EXPECT_DOUBLE_EQ(m.update(0.65, 10.0, false, 4.0, 0.1), 0.0);
}

TEST(Progress, ClosedPathWraps)
{
  of::ProgressMonitor m;
  m.update(9.9, 10.0, true, 0.0, 0.1);
  EXPECT_DOUBLE_EQ(m.update(0.1, 10.0, true, 1.0, 0.1), 0.0);    // 0.2 m across the seam
}

TEST(Supervisor, BlocksOnlyWhenPathBlockedAndResumesAfterClear)
{
  of::BlockedParams bp;
  bp.enabled = true;
  of::BlockedSupervisor sv;
  EXPECT_FALSE(sv.update(bp, false, 30.0, 0.0));   // stalled, path clear: not an obstacle
  EXPECT_FALSE(sv.update(bp, true, 10.0, 1.0));    // obstacle, still progressing
  EXPECT_TRUE(sv.update(bp, true, 20.0, 2.0));
  EXPECT_TRUE(sv.update(bp, false, 21.0, 3.0));    // clear, waiting resume_delay
  EXPECT_TRUE(sv.update(bp, true, 22.0, 4.0));     // back: timer restarts
  EXPECT_TRUE(sv.update(bp, false, 23.0, 5.0));
  EXPECT_TRUE(sv.update(bp, false, 24.0, 6.5));
  EXPECT_FALSE(sv.update(bp, false, 25.0, 7.0));   // clear for 2 s
}

TEST(Status, MostSignificantReactionWins)
{
  EXPECT_STREQ("FOLLOWING", of::pointSetStatus(false, 1.0, false));
  EXPECT_STREQ("SLOWED", of::pointSetStatus(false, 0.4, false));
  EXPECT_STREQ("AVOIDING", of::pointSetStatus(false, 0.4, true));
  EXPECT_STREQ("STOPPED", of::pointSetStatus(false, 0.0, true));
  EXPECT_STREQ("BLOCKED", of::pointSetStatus(true, 0.0, true));
  EXPECT_STREQ("BLOCKED", of::pointSetStatus(true, 1.0, false));
}

TEST(Status, GovernorScaleSetsSlowedAndStopped)
{
  of::GovernorParams gp;
  gp.enabled = true;
  gp.half_width = 0.30;
  gp.body_extent = 0.32;
  gp.stop_gap = 0.08;
  gp.caution_gap = 0.45;
  const Vec2 center{0.0, 0.0};
  const Vec2 heading{1.0, 0.0};
  auto status = [&](double obstacle_x) {
      Vec2 field{1.0, 0.0};
      const double scale = of::governHeading(field, center, heading, {{obstacle_x, 0.0}}, gp);
      return std::string(of::pointSetStatus(false, scale, false));
    };
  EXPECT_EQ("FOLLOWING", status(0.32 + 1.0));   // gap 1.0 m: beyond the caution gap
  EXPECT_EQ("SLOWED", status(0.32 + 0.25));     // gap 0.25 m: inside it
  EXPECT_EQ("STOPPED", status(0.32 + 0.05));    // gap 0.05 m: at the stop gap
}
