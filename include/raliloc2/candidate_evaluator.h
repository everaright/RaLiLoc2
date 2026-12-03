#pragma once
#include "raliloc2/raliloc2_common.h"
namespace raliloc2 {
struct CandidateAcceptanceConfig {
  int min_matched = 200;
  double max_rmse = 0.3;
  double min_match_ratio = 0.5;
  double max_translation_update = 2.0;
  double max_rotation_update_deg = 10.0;
};
class CandidateEvaluator {
 public:
  explicit CandidateEvaluator(const CandidateAcceptanceConfig& config = CandidateAcceptanceConfig())
      : config_(config) {}
  void setConfig(const CandidateAcceptanceConfig& config) { config_ = config; }
  bool passes(const AlignmentMetrics& metrics, double translation_update,
              double rotation_update_deg) const;
  bool better(const AlignmentMetrics& candidate, const AlignmentMetrics& current) const;
 private:
  CandidateAcceptanceConfig config_;
};
} // namespace raliloc2
