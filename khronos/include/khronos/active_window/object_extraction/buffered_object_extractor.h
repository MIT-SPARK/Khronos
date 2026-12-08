#pragma once

#include "khronos/active_window/data/frame_data_buffer.h"
#include "khronos/active_window/object_extraction/object_extractor.h"

namespace khronos {

//! Base for static extractors that replay retained frames after track retirement.
class BufferedObjectExtractor : public ObjectExtractor {
 public:
  explicit BufferedObjectExtractor(const FrameDataBuffer::Config& config) : frames_(config) {}

  void update(const FrameData::Ptr& data, const Tracks& tracks) override {
    frames_.trimBuffer(tracks);
    frames_.storeData(data);
  }

  Task prepare() override {
    return [this, frames = frames_](const Track& track) { return extractObject(track, frames); };
  }

  virtual KhronosObjectAttributes::Ptr extractObject(const Track& track,
                                                     const FrameDataBuffer& frames) = 0;

 private:
  FrameDataBuffer frames_;
};

}  // namespace khronos
