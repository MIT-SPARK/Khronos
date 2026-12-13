#pragma once

#include <config_utilities/factory.h>
#include <config_utilities/virtual_config.h>
#include <hydra/backend/association_strategies.h>
#include <hydra/backend/merge_tracker.h>
#include <hydra/backend/update_functions.h>
#include <hydra/utils/active_window_tracker.h>
#include <hydra/utils/verbosity_config.h>

#include "khronos/common/common_types.h"
namespace khronos {
using hydra::MergeList;
using hydra::ReconciliationInfo;
using hydra::SharedDsgInfo;
using spark_dsg::LayerView;
struct UpdateKhronosObjectsFunctor : public hydra::ReconciliationFunctor {
  struct Config : hydra::VerbosityConfig {
    //! Require merges to have same semantic label
    bool merge_require_same_label = true;
    //! Require merges to not be co-visible
    bool merge_require_no_co_visibility = false;
    //! Min IOU to be considered a merge
    double merge_min_iou = 0.5;
    //! Association strategy for finding matches to active nodes
    hydra::MergeProposer::Config merge_proposer = {
        config::VirtualConfig<hydra::AssociationStrategy>{
            hydra::association::SemanticNearestNode::Config{}}};
  } const config;

  explicit UpdateKhronosObjectsFunctor(const Config& config);
  Hooks hooks() const override;
  void call(const DynamicSceneGraph& unmerged,
            SharedDsgInfo& /* dsg */,
            const ReconciliationInfo::ConstPtr& info) const override;

  MergeList findMerges(const DynamicSceneGraph& graph,
                       const ReconciliationInfo::ConstPtr& info) const;

  const hydra::MergeProposer merge_proposer;

  mutable hydra::ActiveWindowTracker active_tracker;

 private:
  inline static const auto registration_ =
      config::RegistrationWithConfig<hydra::ReconciliationFunctor,
                                     UpdateKhronosObjectsFunctor,
                                     Config>("UpdateKhronosObjectsFunctor");
};

void declare_config(UpdateKhronosObjectsFunctor::Config& config);

}  // namespace khronos
