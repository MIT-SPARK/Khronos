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

#include "khronos/active_window/object_extraction/object_worker_pool.h"

#include <memory>

#include <config_utilities/config.h>
#include <hydra/utils/logging.h>
#include <spark_dsg/node_attributes.h>

namespace khronos {

using namespace std::chrono_literals;
using hydra::timing::ElapsedTimeRecorder;
using spark_dsg::NodeAttributes;

void declare_config(ObjectWorkerPool::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("ObjectWorkerPool::Config");
  field(config.num_workers, "num_workers");
  field(config.poll_time_us, "poll_time_us");
}

ObjectWorkerPool::Request::Request(TimeStamp stamp, Track track, ObjectExtractor::Task task)
    : stamp(stamp), track(std::move(track)), task(std::move(task)) {}

ObjectWorkerPool::ObjectWorkerPool(const Config& config,
                                   std::unique_ptr<ObjectExtractor>&& extractor,
                                   std::shared_ptr<TrackLogger> logger,
                                   std::unique_ptr<DynamicObjectExtractor> dynamic_extractor)
    : config(config),
      should_shutdown_(false),
      curr_workers_(0),
      extractor_(std::move(extractor)),
      dynamic_extractor_(std::move(dynamic_extractor)),
      logger_(std::move(logger)) {
  if (extractor_ || dynamic_extractor_) {
    spin_thread_ = std::make_unique<std::thread>(&ObjectWorkerPool::spin, this);
  }
}

ObjectWorkerPool::~ObjectWorkerPool() { stop(); }

void ObjectWorkerPool::stop() {
  join();
  should_shutdown_ = true;
  if (spin_thread_) {
    spin_thread_->join();
  }

  spin_thread_.reset();
}

void ObjectWorkerPool::join() {
  MLOG(1, "Joining {} extraction threads!", curr_workers_);
  // Queued requests are pending too. The spin thread counts a request as a worker before it
  // pops it, so a request is always either queued or counted.
  while (!work_queue_.empty() || curr_workers_ > 0) {
    MLOG(4, "Waiting on {} extraction threads to finish!", curr_workers_);
    std::this_thread::sleep_for(10ms);
  }
}

size_t ObjectWorkerPool::numRunning() const { return curr_workers_; }

bool ObjectWorkerPool::extractionEnabled(bool is_dynamic) const {
  if (is_dynamic) {
    return dynamic_extractor_ != nullptr;
  } else {
    return extractor_ != nullptr;
  }
}

void ObjectWorkerPool::submit(TimeStamp stamp, Track track) {
  using hydra::NodeUpdate;

  auto evicted = logger_ ? logger_->takeEvicted(track) : TrackLogger::EvictedObservations{};
  ObjectExtractor::Task task;
  if (track.is_dynamic && dynamic_extractor_) {
    task = [this](const Track& track) { return dynamic_extractor_->extract(track, true); };
  } else if (!track.is_dynamic && extractor_) {
    task = extractor_->prepare();
  }

  if (!task) {
    if (logger_) {
      logger_->log(track, FrameDataBuffer({}), false, std::move(evicted));
    }

    std::lock_guard<std::mutex> lock(output_mutex_);
    const auto id = static_cast<size_t>(track.id);
    output_.emplace_back(NodeUpdate{nullptr, id, NodeUpdate::UpdateType::Delete});
    return;
  }

  auto request = std::make_shared<Request>(stamp, std::move(track), std::move(task));
  request->evicted = std::move(evicted);
  work_queue_.push(std::move(request));
}

void ObjectWorkerPool::update(const FrameData::Ptr& data, Tracks& tracks) {
  if (dynamic_extractor_) {
    dynamic_extractor_->update(*data, tracks);
  }

  if (extractor_) {
    extractor_->update(data, tracks);
  }

  if (logger_) {
    logger_->snapshot(*data, tracks);
  }
}

KhronosObjectAttributes::Ptr ObjectWorkerPool::extractDynamic(const Track& track,
                                                              bool final) const {
  return dynamic_extractor_ ? dynamic_extractor_->extract(track, final) : nullptr;
}

void ObjectWorkerPool::fill(hydra::LayerUpdate& update) {
  std::lock_guard<std::mutex> lock(output_mutex_);
  std::move(output_.begin(), output_.end(), std::back_inserter(update.updates));
  output_.clear();
}

void ObjectWorkerPool::spin() {
  while (!should_shutdown_) {
    if (!work_queue_.poll(config.poll_time_us)) {
      continue;
    }

    if (config.num_workers && curr_workers_ >= config.num_workers) {
      continue;
    }

    curr_workers_++;
    std::thread(&ObjectWorkerPool::runOnce, this, work_queue_.pop()).detach();
  }
}

void ObjectWorkerPool::runOnce(Request::Ptr req) const {
  using hydra::NodeUpdate;
  using spark_dsg::NodeAttributes;

  const auto start = std::chrono::high_resolution_clock::now();
  KhronosObjectAttributes::Ptr attrs;
  try {
    attrs = req->task(req->track);
  } catch (const std::exception& error) {
    MLOG_NAMED(ERROR, "Extraction failed for track {}: {}", req->track.id, error.what());
  }

  req->task = {};
  const auto stop = std::chrono::high_resolution_clock::now();

  ElapsedTimeRecorder::instance().record("active_window/extract_object", req->stamp, stop - start);
  if (logger_) {
    logger_->log(req->track, FrameDataBuffer({}), attrs != nullptr, std::move(req->evicted));
  }

  if (attrs) {
    // The track left the active window, so its object is archived from here on.
    attrs->is_active = false;
  }

  {  // output critical section
    std::lock_guard<std::mutex> lock(output_mutex_);
    const auto id = static_cast<size_t>(req->track.id);
    if (attrs) {
      output_.emplace_back(NodeUpdate{std::shared_ptr<NodeAttributes>(std::move(attrs)), id});
    } else {
      output_.emplace_back(NodeUpdate{nullptr, id, NodeUpdate::UpdateType::Delete});
    }
  }  // end output critical section

  // Only count the worker as done once its result is visible to fill()
  curr_workers_--;
}

}  // namespace khronos
