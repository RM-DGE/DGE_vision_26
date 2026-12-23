#include "association.hpp"

#include <cmath>

namespace rmcs_ekf
{
Measurement Armor2d::pixels() const
{
  Measurement z;
  z << tl.x, tl.y, bl.x, bl.y, tr.x, tr.y, br.x, br.y;
  return z;
}

std::optional<PlateProjection> project_plate(
  const Projector & projector, const Armor3d & pose, const StateVector & x)
{
  const auto left = projector.project(x, pose, false);
  const auto right = projector.project(x, pose, true);
  if (!left || !right) return std::nullopt;
  PlateProjection plate;
  plate.pixels << left->value, right->value;
  plate.H << left->jacobian, right->jacobian;
  return plate;
}

namespace
{
double center_u(const Armor2d & a) { return (a.tl.x + a.bl.x + a.tr.x + a.br.x) * .25; }

bool share_lightbar(const Armor2d & a, const Armor2d & b)
{
  const auto same = [&](cv::Point2f top, cv::Point2f bottom) {
    return (top == b.tl && bottom == b.bl) || (top == b.tr && bottom == b.br);
  };
  return same(a.tl, a.bl) || same(a.tr, a.br);
}

struct Pair
{
  int index = -1;
  double rms = std::numeric_limits<double>::infinity();
  double second = std::numeric_limits<double>::infinity();

  void consider(int i, double error)
  {
    if (error < rms) {
      second = rms;
      rms = error;
      index = i;
    } else if (error < second) {
      second = error;
    }
  }
};
}  // namespace

std::vector<ArmorMatch> associate_armors(
  const StateVector & x, const Projector & projector,
  const std::vector<Armor2d> & observations, double gap_px, UpdateReport & report)
{
  if (observations.empty()) return {};
  std::array<std::optional<PlateProjection>, 4> projection;
  std::array<Pair, 4> best;
  int anchor = -1;
  for (int id = 0; id < 4; ++id) {
    const auto pose = armor_pose(x, id);
    if (!projector.front_facing(pose)) continue;
    projection[id] = project_plate(projector, pose, x);
    if (!projection[id]) continue;
    for (int i = 0; i < static_cast<int>(observations.size()); ++i) {
      const double rms = .5 * (observations[i].pixels() - projection[id]->pixels).norm();
      best[id].consider(i, rms);
    }
    if (anchor < 0 || best[id].rms < best[anchor].rms) anchor = id;
  }
  if (anchor < 0) return {};

  // 只确定对应关系。两块板均使用帧初先验，互不依赖校正结果。
  std::vector<ArmorMatch> matches;
  auto add = [&](int id, const Pair & pair) {
    if (pair.second - pair.rms < gap_px) {
      report.ambiguous = true;
      report.candidate_count[id] = 2;
      return;
    }
    const auto & obs = observations[pair.index];
    const auto & p = *projection[id];
    report.observation_id[id] = obs.id;
    report.candidate_count[id] = 1;
    matches.push_back({id, obs.pixels() - p.pixels, p.H});
  };
  add(anchor, best[anchor]);
  if (matches.empty() || observations.size() == 1) return matches;

  const auto & first = observations[best[anchor].index];
  int neighbor = -1;
  Pair next;
  for (int i = 0; i < static_cast<int>(observations.size()); ++i) {
    const auto & obs = observations[i];
    if (i == best[anchor].index || share_lightbar(first, obs)) continue;
    const int id = (anchor + (center_u(obs) > center_u(first) ? 1 : 3)) % 4;
    if (!projection[id]) continue;
    next.consider(i, .5 * (obs.pixels() - projection[id]->pixels).norm());
    if (next.index == i) neighbor = id;
  }
  if (neighbor >= 0) add(neighbor, next);
  return matches;
}
}  // namespace rmcs_ekf
