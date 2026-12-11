#pragma once

#include "khronos/active_window/data/frame_data_buffer.h"
#include "khronos/active_window/object_extraction/object_extractor.h"

namespace khronos {

//! Base for static extractors that replay retained frames after track retirement.
class BufferedObjectExtractor : public ObjectExtractor {
 public:
  struct Config {
    FrameDataBuffer::Config frame_data_buffer;
  } const config;

  explicit BufferedObjectExtractor(const Config& config);

  void update(const FrameData::Ptr& data, const Tracks& tracks) override;

  Task prepare() override;

  //! Non-threadsafe version of extraction (use `prepare() in multi-threaded context)
  virtual KhronosObjectAttributes::Ptr extractObject(const Track& track) override;

 protected:
  virtual KhronosObjectAttributes::Ptr extractImpl(const Track& track,
                                                   const FrameDataBuffer& frames) = 0;

 private:
  FrameDataBuffer frames_;
};

void declare_config(BufferedObjectExtractor::Config& config);

}  // namespace khronos
