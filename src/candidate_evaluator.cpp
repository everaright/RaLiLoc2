#include "raliloc2/candidate_evaluator.h"
#include <cmath>
namespace raliloc2 {
bool CandidateEvaluator::passes(const AlignmentMetrics& m,double dt,double dr) const {
  return m.num_matched >= config_.min_matched &&
         m.rmse <= config_.max_rmse &&
         m.match_ratio >= config_.min_match_ratio &&
         dt < config_.max_translation_update &&
         dr < config_.max_rotation_update_deg;
}
bool CandidateEvaluator::better(const AlignmentMetrics& candidate,const AlignmentMetrics& current) const {
  return candidate.match_ratio > current.match_ratio ||
      (std::abs(candidate.match_ratio-current.match_ratio)<1e-6 && candidate.rmse<current.rmse);
}
} // namespace raliloc2
