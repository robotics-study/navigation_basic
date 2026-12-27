#pragma once

#include <set>
#include <string>

#include "navigation/core/planner.hpp"

namespace navigation::global_planning {

// FCIT* — Fully Connected Informed Trees (Wilson, Thomason, Kingston, Kavraki & Gammell 2025, ICRA).
// Instead of restricting the candidate graph to a shrinking radius-neighbour RGG
// (as BIT*/AIT*/EIT* do to bound edge count), FCIT* searches the FULLY CONNECTED
// graph over the current informed batch — every accumulated sample pairs with
// every other — and runs an informed best-first search over it directly, with the
// same lazy edge validation. Dropping the radius trades more (cheap,
// un-collision-checked) candidate edges for a search that can take shortcuts a
// radius graph would miss. The paper builds on BIT* and uses an a priori admissible
// cost-to-go estimate with no reverse search; here a reverse Dijkstra from the goal
// supplies an adaptive one instead (the AIT* idea, Strub & Gammell 2020).
// Probabilistically complete, anytime, asymptotically optimal.
//
// The reverse search and the forward tree are recomputed every batch; only the
// samples, the current solution and the invalid-motion set persist. The sample budget is
// kept modest since the fully connected graph has O(n^2) edges; the paper's per-vertex edge
// queues and SIMD collision checking are not reproduced.
class FcitStarPlanner final : public core::SamplingPlanner {
 public:
  explicit FcitStarPlanner(core::ParamSet params) : core::SamplingPlanner(std::move(params)) {}
  std::string name() const override { return "fcit_star"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::SAMPLING_SPACE};
  }
  core::PlanResult<core::Point> plan(core::SamplingSpace<core::Point>& space,
                                     const core::Point& start, const core::Point& goal,
                                     core::TraceRecorder* recorder) override;
};

}  // namespace navigation::global_planning
