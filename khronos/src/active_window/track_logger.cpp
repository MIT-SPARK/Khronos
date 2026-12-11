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

#include "khronos/active_window/track_logger.h"

#include <algorithm>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <tuple>
#include <unordered_set>

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/types/path.h>
#include <config_utilities/validation.h>
#include <hydra/input/input_data_io.h>
#include <hydra/utils/data_directory.h>
#include <hydra/utils/logging.h>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include "khronos/active_window/data/frame_data_buffer.h"

namespace khronos {
namespace {

using Json = nlohmann::ordered_json;

// Same layout as the world_T_body of Hydra's keyframe archives; nlohmann writes non-finite
// numbers as null (JSON has no nan/inf)
Json poseToJson(const Eigen::Isometry3d& pose) {
  const Eigen::Vector3d p = pose.translation();
  const Eigen::Quaterniond q(pose.linear());
  return {{"translation_m", {p.x(), p.y(), p.z()}},
          {"rotation_wxyz", {q.w(), q.x(), q.y(), q.z()}}};
}

std::string encodeImage(const std::string& extension,
                        const cv::Mat& image,
                        const std::vector<int>& params = {}) {
  std::vector<uchar> bytes;
  if (!cv::imencode(extension, image, bytes, params)) {
    throw std::runtime_error("failed to encode a '" + extension + "' image");
  }

  return std::string(bytes.begin(), bytes.end());
}

// Ranking of observations for keeping images: higher score first, then older, then by sensor (a
// total order, so the kept set does not depend on which frames were still buffered)
bool ranksBefore(double lhs_score,
                 TimeStamp lhs_stamp,
                 const std::string& lhs_sensor,
                 double rhs_score,
                 TimeStamp rhs_stamp,
                 const std::string& rhs_sensor) {
  if (lhs_score != rhs_score) {
    return lhs_score > rhs_score;
  }

  return lhs_stamp != rhs_stamp ? lhs_stamp < rhs_stamp : lhs_sensor < rhs_sensor;
}

bool ranksBefore(const TrackLogger::EvictedObservation& lhs,
                 const TrackLogger::EvictedObservation& rhs) {
  return ranksBefore(lhs.score, lhs.stamp, lhs.sensor, rhs.score, rhs.stamp, rhs.sensor);
}

const MeasurementCluster* findCluster(const FrameData& frame, int id) {
  const auto it =
      std::find_if(frame.semantic_clusters.begin(),
                   frame.semantic_clusters.end(),
                   [id](const MeasurementCluster& cluster) { return cluster.id == id; });
  return it == frame.semantic_clusters.end() ? nullptr : &*it;
}

// An observation's full-size segmentation mask, its inclusive 2D bounding box and its
// track.json metadata members
struct RenderedObservation {
  cv::Mat mask;
  std::optional<cv::Rect> bbox;
  Json metadata;
};

RenderedObservation render(const FrameData& frame, const MeasurementCluster& cluster) {
  RenderedObservation result;
  const auto& input = frame.input;
  const auto& reference = input.color_image.empty() ? input.depth_image : input.color_image;
  if (!reference.empty()) {
    result.mask = cv::Mat::zeros(reference.size(), CV_8UC1);
    for (const auto& pixel : cluster.pixels) {
      if (pixel.u >= 0 && pixel.u < result.mask.cols && pixel.v >= 0 &&
          pixel.v < result.mask.rows) {
        result.mask.at<uint8_t>(pixel.v, pixel.u) = 255;
      }
    }

    const auto rect = cv::boundingRect(result.mask);
    if (rect.area() > 0) {
      result.bbox = rect;
    }
  }

  // image_size is the size of the image the mask and bbox refer to (sensors other than
  // cameras have no width/height in their record)
  result.metadata = {{"timestamp_ns", input.timestamp_ns},
                     {"world_T_body", poseToJson(input.world_T_body)},
                     {"sensor", input.getSensor().name},
                     {"image_size", nullptr},
                     {"bbox_2d", nullptr}};
  if (!reference.empty()) {
    result.metadata["image_size"] = {reference.cols, reference.rows};
  }

  if (result.bbox) {
    const auto& bbox = *result.bbox;
    result.metadata["bbox_2d"] = {
        bbox.x, bbox.y, bbox.x + bbox.width - 1, bbox.y + bbox.height - 1};
  }

  return result;
}

}  // namespace

void declare_config(TrackLogger::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("TrackLogger::Config");
  field<Path>(config.log_path, "log_path");
  field(config.max_images_per_object, "max_images_per_object");
  enum_field(config.score,
             "score",
             {{TrackLogger::Config::Score::kSegmentSize, "segment_size"},
              {TrackLogger::Config::Score::kBBoxVolume, "bbox_volume"}});
  field(config.save_depth, "save_depth");
  field(config.save_mask_rle, "save_mask_rle");
  field(config.keep_images_of_dropped_tracks, "keep_images_of_dropped_tracks");
  field(config.jpeg_quality, "jpeg_quality");
  field(config.max_queue_size, "max_queue_size");
  checkInRange(config.jpeg_quality, 0, 100, "jpeg_quality");
}

TrackLogger::TrackLogger(const Config& config, const hydra::RobotConfig& robot)
    : config(config::checkValid(config)), robot_id_(robot.robot_id) {
  if (config.log_path.empty()) {
    return;
  }

  std::filesystem::create_directories(config.log_path);
  thread_ = std::make_unique<std::thread>(&TrackLogger::spin, this);
}

TrackLogger::~TrackLogger() {
  if (!thread_) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    should_shutdown_ = true;
  }

  cv_.notify_all();
  thread_->join();
}

void TrackLogger::snapshot(const FrameData& frame, const Tracks& tracks) {
  if (!thread_) {
    return;
  }

  try {
    const auto stamp = frame.input.timestamp_ns;
    const auto& sensor = frame.input.getSensor().name;
    noteSensor(frame.input.getSensor());
    std::lock_guard<std::mutex> lock(evicted_mutex_);

    // Move the snapshots of absorbed tracks to their absorber and drop those of tracks that are
    // gone (e.g. deleted, or absorbed by a track that is gone)
    std::unordered_set<int> live;
    for (const auto& track : tracks) {
      live.insert(track.id);
      for (const auto id : track.absorbed_track_ids) {
        const auto it = evicted_.find(id);
        if (it == evicted_.end()) {
          continue;
        }

        auto absorbed = std::move(it->second);
        evicted_.erase(it);
        auto& target = evicted_[track.id];
        std::move(absorbed.begin(), absorbed.end(), std::back_inserter(target));
        limitImages(target);
      }
    }

    for (auto it = evicted_.begin(); it != evicted_.end();) {
      it = live.count(it->first) ? std::next(it) : evicted_.erase(it);
    }

    std::optional<Images> frame_images;  // color and depth are encoded once per frame
    for (const auto& track : tracks) {
      for (const auto& observation : track.observations) {
        if (observation.stamp != stamp || observation.sensor != sensor ||
            observation.semantic_cluster_id == -1) {
          continue;
        }

        const auto cluster = findCluster(frame, observation.semantic_cluster_id);
        if (!cluster) {
          continue;
        }

        auto& track_evicted = evicted_[track.id];
        const auto duplicate =
            std::any_of(track_evicted.begin(), track_evicted.end(), [&](const auto& other) {
              return other.stamp == stamp && other.sensor == sensor &&
                     other.cluster_id == observation.semantic_cluster_id;
            });
        if (duplicate) {
          continue;
        }

        auto rendered = render(frame, *cluster);
        EvictedObservation evicted;
        evicted.stamp = stamp;
        evicted.sensor = sensor;
        evicted.cluster_id = observation.semantic_cluster_id;
        evicted.score = score(*cluster);
        evicted.metadata = std::move(rendered.metadata);
        if (config.save_mask_rle && rendered.bbox) {
          evicted.mask_rle = encodeMaskRle(rendered.mask);
        }

        // only encode images if the observation is among the best of the track so far
        size_t num_better = 0;
        for (const auto& other : track_evicted) {
          num_better += other.images && ranksBefore(other, evicted);
        }

        if (num_better < config.max_images_per_object) {
          auto images =
              encodeImages(frame.input, rendered.mask, frame_images ? &*frame_images : nullptr);
          if (!frame_images) {
            frame_images = images;
          }

          evicted.images = std::make_shared<Images>(std::move(images));
        }

        track_evicted.push_back(std::move(evicted));
        limitImages(track_evicted);
      }
    }
  } catch (const std::exception& e) {
    MLOG_NAMED(WARN, "Failed to snapshot frame {}: {}", frame.input.timestamp_ns, e.what());
  }
}

void TrackLogger::limitImages(EvictedObservations& observations) const {
  std::vector<EvictedObservation*> with_images;
  for (auto& observation : observations) {
    if (observation.images) {
      with_images.push_back(&observation);
    }
  }

  if (with_images.size() <= config.max_images_per_object) {
    return;
  }

  std::sort(with_images.begin(), with_images.end(), [](const auto* lhs, const auto* rhs) {
    return ranksBefore(*lhs, *rhs);
  });
  for (size_t i = config.max_images_per_object; i < with_images.size(); ++i) {
    with_images[i]->images.reset();
  }
}

TrackLogger::EvictedObservations TrackLogger::takeEvicted(const Track& track) {
  EvictedObservations result;
  if (!thread_) {
    return result;
  }

  std::lock_guard<std::mutex> lock(evicted_mutex_);
  std::vector<int> ids(track.absorbed_track_ids.begin(), track.absorbed_track_ids.end());
  ids.push_back(track.id);
  for (const auto id : ids) {
    const auto it = evicted_.find(id);
    if (it == evicted_.end()) {
      continue;
    }

    std::move(it->second.begin(), it->second.end(), std::back_inserter(result));
    evicted_.erase(it);
  }

  // absorbed tracks may each hold their best images; only the track's best are needed
  limitImages(result);
  return result;
}

void TrackLogger::log(const Track& track,
                      bool extracted,
                      EvictedObservations evicted,
                      const FrameDataBuffer* frames) {
  if (!thread_) {
    return;
  }

  try {
    std::map<std::tuple<TimeStamp, std::string, int>, size_t> evicted_index;
    for (size_t i = 0; i < evicted.size(); ++i) {
      evicted_index.emplace(
          std::make_tuple(evicted[i].stamp, evicted[i].sensor, evicted[i].cluster_id), i);
    }

    Request request{track.id, track.absorbed_track_ids, std::nullopt, {}, extracted};
    if (track.semantics) {
      request.semantic_label = track.semantics->category_id;
    }

    for (const auto& observation : track.observations) {
      if (observation.semantic_cluster_id == -1) {
        continue;
      }

      const auto frame = frames ? frames->getData(observation.stamp, observation.sensor) : nullptr;
      if (frame) {
        request.sources.push_back({frame, observation.semantic_cluster_id, std::nullopt});
        continue;
      }

      const auto it = evicted_index.find(
          {observation.stamp, observation.sensor, observation.semantic_cluster_id});
      if (it != evicted_index.end()) {
        request.sources.push_back(
            {nullptr, observation.semantic_cluster_id, std::move(evicted[it->second])});
        evicted_index.erase(it);
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (config.max_queue_size && queue_.size() >= config.max_queue_size) {
      MLOG_NAMED(WARN, "Queue full ({}), dropping track {}", queue_.size(), track.id);
      return;
    }

    queue_.push_back(std::move(request));
  } catch (const std::exception& e) {
    MLOG_NAMED(WARN, "Failed to queue track {}: {}", track.id, e.what());
    return;
  }

  cv_.notify_all();
}

void TrackLogger::flush() {
  if (!thread_) {
    return;
  }

  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait(lock, [this] { return queue_.empty() && !writing_; });
}

void TrackLogger::spin() {
  while (true) {
    Request request;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] { return should_shutdown_ || !queue_.empty(); });
      if (queue_.empty()) {
        return;  // only exit once every queued track is written
      }

      request = std::move(queue_.front());
      queue_.pop_front();
      writing_ = true;
    }

    try {
      write(request);
    } catch (const std::exception& e) {
      MLOG_NAMED(WARN, "Failed to write track {}: {}", request.track_id, e.what());
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      writing_ = false;
    }

    cv_.notify_all();
  }
}

std::string TrackLogger::encodeMaskRle(const cv::Mat& mask) {
  std::stringstream ss;
  ss << "[";
  if (mask.empty()) {
    ss << "]";
    return ss.str();
  }

  CV_Assert(mask.type() == CV_8UC1);
  bool foreground = false;
  size_t run = 0;
  bool first = true;
  for (int r = 0; r < mask.rows; ++r) {
    const auto row = mask.ptr<uint8_t>(r);
    for (int c = 0; c < mask.cols; ++c) {
      const bool value = row[c] != 0;
      if (value == foreground) {
        ++run;
        continue;
      }

      ss << (first ? "" : ",") << run;
      first = false;
      foreground = value;
      run = 1;
    }
  }

  ss << (first ? "" : ",") << run << "]";
  return ss.str();
}

double TrackLogger::score(const MeasurementCluster& cluster) const {
  return config.score == Config::Score::kBBoxVolume
             ? static_cast<double>(cluster.bounding_box.volume())
             : static_cast<double>(cluster.pixels.size());
}

TrackLogger::Images TrackLogger::encodeImages(const hydra::InputData& input,
                                              const cv::Mat& mask,
                                              const Images* frame) const {
  Images images;
  if (frame) {
    images.color = frame->color;
    images.depth = frame->depth;
  } else {
    const std::vector<int> jpeg_params{cv::IMWRITE_JPEG_QUALITY, config.jpeg_quality};
    if (input.color_image.channels() == 3) {
      cv::Mat bgr;
      cv::cvtColor(input.color_image, bgr, cv::COLOR_RGB2BGR);
      images.color = std::make_shared<std::string>(encodeImage(".jpg", bgr, jpeg_params));
    } else if (!input.color_image.empty()) {
      images.color =
          std::make_shared<std::string>(encodeImage(".jpg", input.color_image, jpeg_params));
    }

    if (config.save_depth && input.depth_image.type() == CV_32FC1) {
      cv::Mat depth_m = input.depth_image.clone();
      cv::patchNaNs(depth_m, 0.0);
      depth_m.setTo(0.0f, depth_m == std::numeric_limits<float>::infinity());
      depth_m.setTo(0.0f, depth_m < 0.0f);
      cv::Mat depth_mm;
      depth_m.convertTo(depth_mm, CV_16UC1, 1000.0);  // saturates at 65535
      images.depth = std::make_shared<std::string>(encodeImage(".png", depth_mm));
    }
  }

  if (!mask.empty()) {
    images.mask = encodeImage(".png", mask);
  }

  return images;
}

void TrackLogger::write(const Request& request) const {
  struct Candidate {
    const FrameData* frame;  // buffered frame, or
    const MeasurementCluster* cluster;
    const EvictedObservation* evicted;  // snapshot of a dropped frame
    TimeStamp stamp;
    const std::string* sensor;
    double score;
  };

  std::vector<Candidate> candidates;
  for (const auto& source : request.sources) {
    if (source.evicted) {
      const auto& evicted = *source.evicted;
      candidates.push_back(
          {nullptr, nullptr, &evicted, evicted.stamp, &evicted.sensor, evicted.score});
      continue;
    }

    const auto cluster = findCluster(*source.frame, source.cluster_id);
    if (!cluster) {
      continue;
    }

    const auto& input = source.frame->input;
    noteSensor(input.getSensor());
    candidates.push_back({source.frame.get(),
                          cluster,
                          nullptr,
                          input.timestamp_ns,
                          &input.getSensor().name,
                          score(*cluster)});
  }

  // only the best observations of extracted tracks keep their images; tracks that extraction
  // dropped (mostly short-lived, low-confidence detections) are metadata only by default
  const size_t max_kept =
      request.extracted || config.keep_images_of_dropped_tracks ? config.max_images_per_object : 0;
  std::vector<bool> kept(candidates.size(), true);
  std::vector<size_t> order(candidates.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&candidates](size_t lhs, size_t rhs) {
    const auto& a = candidates[lhs];
    const auto& b = candidates[rhs];
    return ranksBefore(a.score, a.stamp, *a.sensor, b.score, b.stamp, *b.sensor);
  });
  for (size_t i = max_kept; i < order.size(); ++i) {
    kept[order[i]] = false;
  }

  const auto track_path = config.log_path / std::to_string(request.track_id);
  std::filesystem::create_directories(track_path);
  // readers find every sensor a track references in sensors.yaml
  writeSensors();

  Json record{{"version", 1},
              {"robot_id", robot_id_},
              {"track_id", request.track_id},
              {"absorbed_track_ids", request.absorbed_track_ids},
              {"extracted", request.extracted},
              {"semantic_label", nullptr},
              {"observations", Json::array()}};
  if (request.semantic_label) {
    record["semantic_label"] = *request.semantic_label;
  }

  for (size_t k = 0; k < candidates.size(); ++k) {
    const auto& candidate = candidates[k];
    Json metadata;
    std::string mask_rle;
    std::shared_ptr<const Images> images;
    if (candidate.frame) {
      const auto rendered = render(*candidate.frame, *candidate.cluster);
      metadata = rendered.metadata;
      if (kept[k]) {
        images = std::make_shared<Images>(encodeImages(candidate.frame->input, rendered.mask));
      } else if (config.save_mask_rle && rendered.bbox) {
        mask_rle = encodeMaskRle(rendered.mask);
      }
    } else {
      metadata = candidate.evicted->metadata;
      mask_rle = candidate.evicted->mask_rle;
      images = candidate.evicted->images;
      if (kept[k] && !images) {
        // not expected: snapshots keep the images of the track's best observations
        MLOG_NAMED(
            WARN, "Track {}: no images for observation {}", request.track_id, candidate.stamp);
        kept[k] = false;
      }
    }

    const std::string prefix = "obs_" + std::to_string(k) + "_";
    const auto write_file = [&](const std::string* bytes, const std::string& suffix) -> Json {
      if (!kept[k] || !bytes || bytes->empty()) {
        return nullptr;
      }

      const auto file = prefix + suffix;
      hydra::DataDirectory::writeFileAtomic(track_path / file, *bytes);
      return file;
    };

    Json observation{{"k", k}};
    observation.update(metadata);
    observation["mask_rle"] = !kept[k] && !mask_rle.empty() ? Json(mask_rle) : Json(nullptr);
    observation["score"] = candidate.score;
    observation["kept"] = static_cast<bool>(kept[k]);
    observation["color"] = write_file(images ? images->color.get() : nullptr, "color.jpg");
    observation["depth"] = write_file(images ? images->depth.get() : nullptr, "depth.png");
    observation["mask"] = write_file(images ? &images->mask : nullptr, "mask.png");
    record["observations"].push_back(std::move(observation));
  }

  hydra::DataDirectory::writeFileAtomic(track_path / "track.json", record.dump(2) + "\n");
}

void TrackLogger::noteSensor(const hydra::Sensor& sensor) const {
  std::lock_guard<std::mutex> lock(sensors_mutex_);
  if (sensors_.count(sensor.name)) {
    return;
  }

  sensors_.emplace(sensor.name, YAML::Dump(hydra::input::writeSensor(sensor)));
  sensors_written_ = false;
}

void TrackLogger::writeSensors() const {
  std::string contents;
  {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    if (sensors_written_) {
      return;
    }

    YAML::Node records(YAML::NodeType::Sequence);
    for (const auto& [name, record] : sensors_) {
      records.push_back(YAML::Load(record));
    }

    YAML::Node root;
    root["version"] = 1;
    root["sensors"] = records;
    contents = YAML::Dump(root) + "\n";
    sensors_written_ = true;
  }

  try {
    hydra::DataDirectory::writeFileAtomic(config.log_path / "sensors.yaml", contents);
  } catch (...) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    sensors_written_ = false;
    throw;
  }
}

}  // namespace khronos
