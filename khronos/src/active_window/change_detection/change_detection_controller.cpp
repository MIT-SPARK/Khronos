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

#include "khronos/active_window/change_detection/change_detection_controller.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>

namespace khronos {
namespace {

static const auto registration =
    config::RegistrationWithConfig<ChangeDetectionController,
                                   ChangeDetectionController,
                                   ChangeDetectionController::Config>("ChangeDetectionController");

}  // namespace

void declare_config(ChangeDetectionController::Config&) {
  using namespace config;
  name("ChangeDetectionController");
}

ChangeDetectionController::ChangeDetectionController(const Config&) {}

std::string ChangeDetectionController::toString(State state) {
  switch (state) {
    case State::kRunning:
      return "running";
    case State::kPaused:
      return "paused";
    case State::kReset:
      return "reset";
  }
  return "unknown";
}

bool ChangeDetectionController::setEnabled(bool enabled) {
  const bool changed = enabled_.exchange(enabled) != enabled;
  if (enabled) {
    history_empty_ = false;
  }
  onStateChanged(state());
  return changed;
}

ChangeDetectionController::State ChangeDetectionController::state() const {
  if (enabled_) {
    return State::kRunning;
  }
  return history_empty_ ? State::kReset : State::kPaused;
}

void ChangeDetectionController::requestReset() {
  reset_requested_ = true;
  if (!enabled_) {
    history_empty_ = true;
  }
  onStateChanged(state());
}

}  // namespace khronos
