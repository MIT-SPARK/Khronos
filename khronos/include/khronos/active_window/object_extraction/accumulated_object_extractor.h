/** -----------------------------------------------------------------------------
 * Copyright (c) 2024 Massachusetts Institute of Technology.
 * All Rights Reserved.
 *
 * AUTHORS:      Lukas Schmid <lschmid@mit.edu>, Marcus Abate <mabate@mit.edu>,
 *               Yun Chang <yunchang@mit.edu>, Luca Carlone <lcarlone@mit.edu>
 * AFFILIATION:  MIT SPARK Lab, Massachusetts Institute of Technology
 * YEAR:         2024
 * SOURCE:       https://github.com/MIT-SPARK/Khronos
 * LICENSE:      BSD 3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * -------------------------------------------------------------------------- */

#pragma once

#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <config_utilities/factory.h>
#include <hydra/utils/verbosity_config.h>

#include "khronos/active_window/object_extraction/object_extractor.h"

namespace khronos {

//! Accumulates static point geometry during ingestion without retaining RGB-D frames.
class AccumulatedObjectExtractor : public ObjectExtractor {
 public:
  struct Config : hydra::VerbosityConfig {
    Config() : VerbosityConfig("voxel_objects") {}

    //! Workers used for independent track updates.
    std::optional<int> num_threads;

    // Extract only objects with an existence confidence larger than this value [0, 1].
    float min_object_allocation_confidence = 0.5f;

    // Extract only static objects with a bounding box volume in this range [m3].
    float min_object_volume = 0.1f;
    float max_object_volume = 4.0f;

    AccumulatedShape::Config geometry;
    //! Fit bounds to retained points instead of their complete voxel cubes.
    bool fit_point_bounds = false;
    //! Fraction trimmed from each coordinate tail of retained geometry.
    float extent_trim_fraction = 0.0f;
    //! Padding around trimmed extents, in geometry voxels.
    float extent_padding = 1.0f;
    //! Weight extent quantiles by observed pixels rather than retained point count.
    bool weight_extents_by_observations = true;
    //! Range tolerance for projective visibility evidence in meters.
    float depth_tolerance_m = 0.1f;

    //! Keep only the largest connected component of confirmed geometry.
    bool only_largest_component = false;
    //! Maximum separation between connected voxel centers in meters.
    float component_radius_m = 0.2f;
    //! Minimum pixel support relative to the strongest component; zero disables.
    float min_component_support_fraction = 0.0f;
  } const config;

  explicit AccumulatedObjectExtractor(const Config& config);

  virtual ~AccumulatedObjectExtractor() = default;

  void update(const FrameData::Ptr& data, const Tracks& tracks) override;

  Task prepare() override {
    return [this](const Track& track) { return extractObject(track); };
  }

  KhronosObjectAttributes::Ptr extractObject(const Track& track);

 private:
  struct Measurements {
    std::set<int> ids;
    std::vector<std::pair<size_t, Point>> points;
    std::vector<bool> visited;
  };

  std::vector<size_t> associateMeasurements(const AccumulatedShape::Frame& frame,
                                            const Tracks& tracks);
  void gatherMeasurements(const FrameData& data, Measurements& result) const;
  void updateVisibility(const FrameData& data,
                        const std::set<int>& ids,
                        AccumulatedShape& shape) const;
  std::vector<Measurements> measurements_;

  inline static const auto registration_ =
      config::RegistrationWithConfig<ObjectExtractor,
                                     AccumulatedObjectExtractor,
                                     AccumulatedObjectExtractor::Config>(
          "AccumulatedObjectExtractor");
};

void declare_config(AccumulatedObjectExtractor::Config& config);

}  // namespace khronos
