#pragma once

#include <config_utilities/factory.h>
#include <hydra/utils/verbosity_config.h>

#include "khronos/active_window/data/frame_data.h"
#include "khronos/active_window/data/track.h"

namespace khronos {

class DynamicObjectExtractor {
 public:
  virtual ~DynamicObjectExtractor() = default;
  //! Capture current associations using a vertex map in world coordinates.
  virtual void update(const FrameData& data, Tracks& tracks) const = 0;
  //! Apply confidence and displacement gates only when finalizing a track.
  virtual KhronosObjectAttributes::Ptr extract(const Track& track, bool final) const = 0;
};

class DynamicTrajectoryExtractor : public DynamicObjectExtractor {
 public:
  struct Config : hydra::VerbosityConfig {
    Config() : VerbosityConfig("dynamic_objects") {}
    float min_object_allocation_confidence = 0.5f;
    float min_dynamic_displacement = 0.2f;
  } const config;

  explicit DynamicTrajectoryExtractor(const Config& config);
  void update(const FrameData& data, Tracks& tracks) const override;
  KhronosObjectAttributes::Ptr extract(const Track& track, bool final) const override;

 private:
  inline static const auto registration_ =
      config::RegistrationWithConfig<DynamicObjectExtractor, DynamicTrajectoryExtractor, Config>(
          "DynamicTrajectoryExtractor");
};

void declare_config(DynamicTrajectoryExtractor::Config& config);

}  // namespace khronos
