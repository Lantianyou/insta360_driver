#include "insta360_camera/reader.h"

#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <camera/photography_settings.h>
#include <stream/stream_delegate.h>

extern "C" {
#include <libavcodec/avcodec.h>
}

#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>
#include <vector>

#include "insta360_camera/sps_patch.h"

namespace insta360 {

static double monoNow() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec / 1e9;
}

namespace {

enum class CropSide { None, Left, Right };

bool isKeyframeAu(const uint8_t* au, size_t auSize, bool h265) {
  int hdr = -1;
  if (auSize >= 5 && au[0] == 0 && au[1] == 0 && au[2] == 0 && au[3] == 1)
    hdr = au[4];
  else if (auSize >= 4 && au[0] == 0 && au[1] == 0 && au[2] == 1)
    hdr = au[3];
  if (hdr < 0) return false;
  if (h265) {
    const int nal = (hdr >> 1) & 0x3f;
    // HEVC keyframe AUs lead with VPS(32), SPS(33), PPS(34), BLA(16..18), IDR(19..20), or CRA(21).
    return nal == 32 || nal == 33 || nal == 34 || (nal >= 16 && nal <= 21);
  }
  const int nal = hdr & 0x1f;
  // H.264 keyframe AUs lead with SPS(7), PPS(8), or IDR(5).
  return nal == 7 || nal == 8 || nal == 5;
}

class Delegate : public ins_camera::StreamDelegate {
 public:
  Delegate(FrameCallback frameCb, PacketCallback packetCb, bool h265, CropSide cropSide)
      : frameCb_(std::move(frameCb)), packetCb_(std::move(packetCb)), h265_(h265), cropSide_(cropSide) {
    const AVCodec* codec = avcodec_find_decoder(h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264);
    ctx_ = avcodec_alloc_context3(codec);
    ctx_->flags |= AV_CODEC_FLAG_LOW_DELAY;
    ctx_->flags2 |= AV_CODEC_FLAG2_FAST;
    ctx_->thread_count = 1;  // frame-threading adds 1 frame latency/thread
    avcodec_open2(ctx_, codec, nullptr);
    pkt_ = av_packet_alloc();
    frame_ = av_frame_alloc();
  }

  ~Delegate() {
    av_frame_free(&frame_);
    av_packet_free(&pkt_);
    avcodec_free_context(&ctx_);
  }

  void drain() { draining_ = true; }

  void OnAudioData(const uint8_t*, size_t, int64_t) override {}
  void OnGyroData(const std::vector<ins_camera::GyroData>&) override {}
  void OnExposureData(const ins_camera::ExposureData&) override {}

  void OnVideoData(const uint8_t* data, size_t size, int64_t, uint8_t, int streamIndex) override {
    // Exception barrier: this runs on the SDK's stream thread. Anything
    // escaping here (publish failure during shutdown, bad_alloc) would
    // std::terminate the process, skipping StopLiveStreaming+Close and
    // wedging the camera until a physical power cycle.
    try {
      onVideo(data, size, streamIndex);
    } catch (const std::exception& e) {
      fprintf(stderr, "[insta360] callback exception (draining): %s\n", e.what());
      draining_ = true;
    } catch (...) {
      fprintf(stderr, "[insta360] callback exception (draining)\n");
      draining_ = true;
    }
  }

  void onVideo(const uint8_t* data, size_t size, int streamIndex) {
    if (draining_ || streamIndex != 0) return;
    const double arrival = monoNow();

    // H.264 SPS on X3 advertises max_num_reorder_frames=6 on an I/P-only
    // stream; patch it to zero or the decoder buffers 6 frames (+200ms @30fps).
    // X6 streams H.265 with zero reorder buffering (has_b_frames=0), so skip
    // the H.264-specific SPS patcher on HEVC.
    std::vector<uint8_t> patched;
    if (!h265_) patched = sps_patch::patchAnnexb(data, size);
    const uint8_t* au = patched.empty() ? data : patched.data();
    const size_t auSize = patched.empty() ? size : patched.size();
    const bool keyframe = isKeyframeAu(au, auSize, h265_);
    if (!gotKeyframe_) {
      if (!keyframe) return;
      gotKeyframe_ = true;
    }
    if (packetCb_) {
      Packet p;
      p.data = au;
      p.size = auSize;
      p.keyframe = keyframe;
      p.arrivalMono = arrival;
      packetCb_(p);
    }
    pkt_->data = const_cast<uint8_t*>(au);
    pkt_->size = static_cast<int>(auSize);
    if (avcodec_send_packet(ctx_, pkt_) < 0) return;
    while (avcodec_receive_frame(ctx_, frame_) == 0) {
      if (draining_) return;
      int width = frame_->width;
      int height = frame_->height;
      int xOff = 0;
      if (cropSide_ != CropSide::None && width == 2 * height && (height % 2) == 0) {
        width = height;
        if (cropSide_ == CropSide::Right) xOff = width;
      }
      Frame f;
      f.y = frame_->data[0] + xOff;
      f.u = frame_->data[1] + xOff / 2;
      f.v = frame_->data[2] + xOff / 2;
      f.width = width;
      f.height = height;
      f.yStride = frame_->linesize[0];
      f.uvStride = frame_->linesize[1];
      f.arrivalMono = arrival;
      f.decodedMono = monoNow();
      frameCb_(f);
    }
  }

 private:
  FrameCallback frameCb_;
  PacketCallback packetCb_;
  bool h265_ = false;
  CropSide cropSide_ = CropSide::None;
  bool gotKeyframe_ = false;
  AVCodecContext* ctx_ = nullptr;
  AVPacket* pkt_ = nullptr;
  AVFrame* frame_ = nullptr;
  std::atomic<bool> draining_{false};
};

}  // namespace

struct Reader::Impl {
  std::shared_ptr<ins_camera::Camera> cam;
  std::shared_ptr<ins_camera::StreamDelegate> delegate;
  Delegate* delegateRaw = nullptr;
  std::string cameraName;
  std::string serial;
  std::string firmware;
  bool h265 = false;
};

Reader::Reader() : impl_(new Impl) {}

Reader::~Reader() {
  stop();
}

bool Reader::isH265() const {
  return impl_->h265;
}
std::string Reader::cameraName() const {
  return impl_->cameraName;
}
std::string Reader::serial() const {
  return impl_->serial;
}
std::string Reader::firmware() const {
  return impl_->firmware;
}

bool Reader::start(const ReaderOptions& opts, FrameCallback frameCb, PacketCallback packetCb) {
  if (running_) return false;
  // A dying stdout/stderr consumer must not SIGPIPE-kill us mid-session
  // (default disposition terminates without closing the camera session).
  signal(SIGPIPE, SIG_IGN);
  ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);

  ins_camera::DeviceDiscovery discovery;
  auto list = discovery.GetAvailableDevices();
  if (list.empty()) {
    fprintf(stderr,
            "[insta360] no camera found (USB mode? permissions? "
            "dangling session from a killed client?)\n");
    return false;
  }
  // Select the requested serial (for multi-camera rigs), or the first device.
  size_t idx = 0;
  if (!opts.serial.empty()) {
    while (idx < list.size() && list[idx].serial_number != opts.serial) idx++;
    if (idx == list.size()) {
      fprintf(stderr, "[insta360] serial %s not found among %zu device(s)\n", opts.serial.c_str(), list.size());
      discovery.FreeDeviceDescriptors(list);
      return false;
    }
  }
  const bool isX6 = (list[idx].camera_type == ins_camera::CameraType::Insta360X6);
  impl_->cameraName = list[idx].camera_name;
  impl_->serial = list[idx].serial_number;
  impl_->firmware = list[idx].fw_version;

  impl_->cam = std::make_shared<ins_camera::Camera>(list[idx].info);
  impl_->cam->SetTimeout(5000);
  const bool opened = impl_->cam->Open();
  discovery.FreeDeviceDescriptors(list);
  if (!opened) {
    fprintf(stderr, "[insta360] failed to open camera\n");
    impl_->cam.reset();
    return false;
  }

  const bool h265 = impl_->cam->GetVideoEncodeType() == ins_camera::VideoEncodeType::H265;
  impl_->h265 = h265;

  auto keepGoing = [&]() { return !opts.keepGoing || opts.keepGoing(); };
  auto abortableSleepMs = [&](int ms) {
    const int steps = (ms + 249) / 250;
    for (int i = 0; i < steps && keepGoing(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(250));
  };

  CropSide cropSide = CropSide::None;
  if (isX6) {
    // On Insta360 X6, single-lens sensor mode (REAR/FRONT) crops and dewarps
    // the preview to 16:9/9:16 rectilinear video. To get the raw unstitched
    // circular fisheye at 30 fps, stream 360 dual-fisheye (SENSOR_DEVICE_ALL
    // in VIDEO_NORMAL -> 2048x1024@30) and zero-copy crop the requested half:
    // left [0..1024) = rear lens, right [1024..2048) = front lens.
    if (!impl_->cam->SetActiveSensor(ins_camera::SENSOR_DEVICE_ALL)) {
      fprintf(stderr, "[insta360] WARNING: SetActiveSensor(ALL) failed on X6\n");
    }
    if (impl_->cam->GetCurrentFunctionMode() != ins_camera::FUNCTION_MODE_NORMAL_VIDEO) {
      if (!impl_->cam->SetVideoSubMode(ins_camera::VIDEO_NORMAL)) {
        fprintf(stderr, "[insta360] WARNING: SetVideoSubMode(VIDEO_NORMAL) failed on X6\n");
      }
      abortableSleepMs(1000);
    } else {
      abortableSleepMs(750);
    }
    if (opts.sensor == ins_camera::SENSOR_DEVICE_REAR)
      cropSide = CropSide::Left;
    else if (opts.sensor == ins_camera::SENSOR_DEVICE_FRONT)
      cropSide = CropSide::Right;
  } else {
    if (!impl_->cam->SetActiveSensor(static_cast<ins_camera::SensorDevice>(opts.sensor))) {
      fprintf(stderr, "[insta360] WARNING: SetActiveSensor(%d) failed\n", opts.sensor);
    }
  }

  auto delegate = std::make_shared<Delegate>(std::move(frameCb), std::move(packetCb), h265, cropSide);
  impl_->delegateRaw = delegate.get();
  impl_->delegate = delegate;
  impl_->cam->SetStreamDelegate(impl_->delegate);

  ins_camera::LiveStreamParam param;
  const auto res = isX6 ? ins_camera::VideoResolution::RES_1920_960P30 : static_cast<ins_camera::VideoResolution>(opts.resolution);
  param.video_resolution = res;
  param.lrv_video_resulution = res;
  param.video_bitrate = opts.bitrate;
  param.enable_audio = false;
  param.enable_gyro = false;
  param.using_lrv = false;

  // In-process retries: exiting and reconnecting after a failed start wedges
  // the camera's control service.
  bool started = false;
  for (int attempt = 1; attempt <= opts.startRetries && keepGoing(); attempt++) {
    if (impl_->cam->StartLiveStreaming(param)) {
      started = true;
      break;
    }
    fprintf(stderr, "[insta360] StartLiveStreaming failed (attempt %d/%d)\n", attempt, opts.startRetries);
    if (attempt < opts.startRetries) {
      // abortable wait: a launch SIGINT must not sit through ~30s of retries
      // (launch escalates to SIGKILL -> dirty death -> wedged camera)
      abortableSleepMs(isX6 ? 1000 : 8000);
    }
  }
  if (!started) {
    impl_->cam->Close();
    impl_->cam.reset();
    return false;
  }
  running_ = true;
  return true;
}

void Reader::stop() {
  if (!impl_->cam) return;
  // Stop feeding the callback BEFORE StopLiveStreaming: a blocked callback
  // inside the SDK would stall teardown and leave a dangling camera session.
  if (impl_->delegateRaw) impl_->delegateRaw->drain();
  if (running_) {
    impl_->cam->StopLiveStreaming();
    running_ = false;
  }
  impl_->cam->Close();
  impl_->cam.reset();
  impl_->delegate.reset();
  impl_->delegateRaw = nullptr;
}

}  // namespace insta360
