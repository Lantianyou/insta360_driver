# insta360_driver (`insta360_camera`)

Low-latency Insta360 **X3** and **X6** unstitched fisheye reader + Python bindings + ROS 2 publisher.

> **Upstream attribution:** Forked from [specialist-ai/insta360_driver](https://github.com/specialist-ai/insta360_driver) by Hybrid Robotics ([MIT License](LICENSE)). The core architecture—the H.264 SPS reorder patch, low-delay `libavcodec` pipeline, zero-copy ROS 2 component design, pull-based Python bindings, and ArUco glass-to-visible latency methodology—comes directly from upstream.
>
> **What this fork adds:**
> - **Insta360 X6** raw unstitched fisheye streaming (`2048×1024 @ 30 fps` H.265 dual-fisheye with zero-copy `1024×1024` rear/front lens cropping)
> - **Linux `aarch64` (ARM64)** and **`x86_64`** support against **Insta360 CameraSDK 2.2.4**
> - **External SDK discovery** (`INSTA360_SDK_DIR` / local gitignored `sdk/`)—proprietary Insta360 CameraSDK binaries are not redistributed in this repository

## What it does

```
X3 → H.264 single-lens preview over USB (CameraSDK) → SPS reorder patch
   → libavcodec low-delay decode → YUV420 → Python numpy / ROS 2 Image (bgr8 / rgb8 / mono8)

X6 → H.265 360 preview over USB (2048×1024@30, has_b_frames=0)
   → libavcodec low-delay decode → zero-copy YUV420 rear/front crop (1024×1024)
   → Python numpy / ROS 2 Image (bgr8 / rgb8 / mono8)
```

- **X3 SPS patch** (upstream): the X3 advertises `max_num_reorder_frames=6` on an I/P-only H.264 stream; without the patch every compliant decoder adds **+200 ms** of buffering (upstream measured 353 ms vs 155 ms glass-to-glass).
- **X6 raw fisheye path**: on Insta360 X6 (`fw v1.3.59`, CameraSDK 2.2.4), switching to single-lens USB mode (`SENSOR_DEVICE_REAR`/`FRONT`) crops and dewarps the preview to rectilinear `1280×720` / `720×1280` rather than circular fisheye. This driver therefore selects 360 `VIDEO_NORMAL` (`SENSOR_DEVICE_ALL`), receives the raw unstitched `2048×1024 @ 30 fps` H.265 dual-fisheye stream (zero reorder buffering, `has_b_frames=0`), and zero-copy crops the YUV420P planes for `rear` (left `1024×1024`) or `front` (right `1024×1024`), or keeps the full `2048×1024` frame for `all`.
- **Timestamps**: `arrival_mono` / `header.stamp` is the SDK packet arrival time (`CLOCK_MONOTONIC`, mapped to ROS time). True glass-to-stamp age includes the camera's internal pipeline (measured ~120 ms on X3; budget for it downstream).
- **Clean shutdown**: the reader closes the camera session on destruction (`StopLiveStreaming` + `Close`). A `SIGKILL`ed client leaves a dangling session—the camera then refuses connections until physically power cycled. One SDK client per machine.

## Modes

Only probed-good modes are accepted (arbitrary resolution IDs on X3 can produce junk fallback modes or wedge the camera):

| `mode` | X3 output | X6 output (`rear` / `front`) | X6 output (`all`) | X3 glass-to-glass (upstream median) |
|---|---|---|---|---|
| `720` (default) | 720×720 fisheye @30 | 1024×1024 fisheye @30 | 2048×1024 @30 | **~155 ms** |
| `1024` | — | 1024×1024 fisheye @30 | 2048×1024 @30 | — |
| `1280` | 1280×1280 fisheye @30 | 1024×1024 fisheye @30 | 2048×1024 @30 | ~202 ms |
| `1920` | 1920×1920 fisheye @30 | 1024×1024 fisheye @30 | 2048×1024 @30 | ~262 ms |

*(Measured on live Insta360 X6 `fw v1.3.59`, Linux `aarch64`: ~30–31.6 fps, ~4.6 ms median HEVC decode time, zero reorder buffering.)*

## Prerequisites: Insta360 CameraSDK & USB Setup

### 1. Obtain the Insta360 CameraSDK (not redistributed here)

The Insta360 CameraSDK is proprietary and requires developer approval. Every public Insta360 integration omits the SDK binaries so users obtain their own licensed copy:

1. Apply for the Linux **CameraSDK** at <https://www.insta360.com/sdk/apply>.
   - **Insta360 X6** and **Linux `aarch64` (ARM64)** require **CameraSDK ≥ 2.1.8** (tested with **2.2.4**).
   - **Insta360 X3** works with CameraSDK **2.1.1+** (`x86_64` or `aarch64`).
2. Extract the archive matching your host architecture (`linux-x86_64` or `aarch64-none-linux-gnu`) either:
   - directly into `./sdk/` at the repository root (gitignored), **or**
   - anywhere on disk and point CMake/uv to it via `INSTA360_SDK_DIR`:
     ```bash
     export INSTA360_SDK_DIR=/path/to/CameraSDK-2.2.4-...
     ```
   CMake accepts both the standard unpacked Insta360 layout (`<SDK>/include` + `<SDK>/lib/libCameraSDK.so`) and a multi-arch layout (`<SDK>/include` + `<SDK>/lib/<x86_64|aarch64>/libCameraSDK.so`).

### 2. Configure USB permissions and camera USB mode

Install a udev rule for non-root libusb access:

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2e1a", MODE="0666"' | \
  sudo tee /etc/udev/rules.d/99-insta360.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2e1a
```

Set the camera's USB mode to **Android**:
- **X3**: swipe down → Settings → General → USB Mode → **Android**
- **X6 / X5 / X4**: plug in USB, then tap **Android** on the camera screen prompt (device enumerates as `2e1a:0002`, vendor-specific interface rather than `2e1a:100a` Mass Storage)

## Build & Use (Python, no ROS required)

Requires a C++17 compiler, CMake ≥ 3.16, pkg-config, and FFmpeg dev libraries (`libavcodec`, `libavutil`, `libswscale`):

```bash
export INSTA360_SDK_DIR=/path/to/CameraSDK-2.2.4-...  # or extract into ./sdk/
uv sync --dev                    # builds C++ core + nanobind extension
uv run pytest python/tests -q    # runs live hardware test if a camera is attached
```

```python
import insta360_driver as insta360

with insta360.Reader() as reader:
    reader.start(mode=1024, sensor="rear", pixel_format="rgb8")
    print(reader.camera_name, reader.serial, reader.firmware, reader.is_h265)
    frame = reader.read(timeout_ms=2000)
    print(frame.image.shape, frame.arrival_mono)
```

- `mode` is `720`, `1024`, `1280`, or `1920` (on X6, `rear`/`front` delivers `1024×1024` and `all` delivers `1024×2048`).
- `pixel_format` is `bgr8`, `rgb8`, or `mono8` (`mono8` copies the Y plane directly with no colorspace conversion).
- `frame.image` is a NumPy `uint8` array (`HxWx3`, or `HxW` for `mono8`).
- **Pull over push (upstream design):** the C++ stream callback decodes and writes into a single latest-frame slot without touching the Python GIL; `read(timeout_ms)` blocks for the next unseen frame (raising `TimeoutError`), and `latest()` returns the newest frame immediately (or `None` before the first frame). A slow consumer gets the newest frame, never a backlog.
- `arrival_mono` is `CLOCK_MONOTONIC` seconds at packet arrival (before host-side decode); `decoded_mono` is when decode finished.
- Local wheel builds (`uv build --wheel .`) bundle `libinsta360_reader.so` and `libCameraSDK.so` beside `_core` via `$ORIGIN`. **Do not publish built wheels containing `libCameraSDK.so`.**

## Build & Use (C++ only, no ROS)

`insta360::Reader` ([include/insta360_camera/reader.h](include/insta360_camera/reader.h) + [src/reader.cpp](src/reader.cpp) + [include/insta360_camera/sps_patch.h](include/insta360_camera/sps_patch.h)) has no ROS dependencies. `ament_cmake` is auto-detected rather than required:

```bash
cmake -S . -B build -DINSTA360_SDK_DIR=/path/to/CameraSDK-2.2.4-...
cmake --build build
```

Pass `-DINSTA360_BUILD_ROS=ON` to force the ROS 2 node, or `OFF` to omit it inside a colcon workspace.

## Build & Use (ROS 2)

Requires ROS 2 (tested upstream on Jazzy), FFmpeg dev libraries (`libavcodec-dev libswscale-dev`), and `ros-<distro>-ffmpeg-image-transport-msgs` (plus optionally `ros-<distro>-ffmpeg-image-transport` for subscriber-side decoding):

```bash
cd <ws>/src && git clone <this repo> insta360_camera
cd <ws> && colcon build --packages-select insta360_camera \
  --cmake-args -DINSTA360_SDK_DIR=/path/to/CameraSDK-2.2.4-...
```

Run:

```bash
ros2 launch insta360_camera camera.launch.py               # default mode:=720, bgr8
ros2 launch insta360_camera camera.launch.py mode:=1024   # explicit native X6 mode
ros2 launch insta360_camera camera.launch.py mode:=1280
ros2 launch insta360_camera camera.launch.py pixel_format:=mono8
```

Each camera in `cameras` publishes under its own name (default `/insta360_camera`):
- `<name>/image_raw` — decoded `sensor_msgs/Image` (`bgr8` or `mono8`), QoS `RELIABLE keep_last(1)`.
- `<name>/image_raw/ffmpeg` — `FFMPEGPacket` pass-through of the camera's own bitstream (`h264` on X3, `hevc` on X6).

### Zero-copy / composition

The node is an `rclcpp_components` component (`insta360_camera::CameraNode`). Load it into the same `component_container` as your consumer with intra-process comms enabled on **both** components:

```bash
ros2 run rclcpp_components component_container &
ros2 component load /ComponentManager insta360_camera insta360_camera::CameraNode -e use_intra_process_comms:=true
ros2 component load /ComponentManager <your_pkg> <YourConsumer> -e use_intra_process_comms:=true
```

Parameters: `cameras` (`["name"]` or `["name:serial"]`), `mode` (`720|1024|1280|1920`), `pixel_format` (`bgr8|mono8`), `sensor` (`rear|front|all`), `bitrate`, `publish_h264`. Conversions are skipped while a topic has no subscribers.

### Multiple cameras

**One node drives every camera.** The CameraSDK binds a fixed local port per process, so two reader processes cannot coexist (`bind: Address already in use`). List every camera in `cameras` as `"name:serial"`:

```bash
ros2 run insta360_camera camera_node --ros-args \
  -p cameras:="[left_camera:<left_serial>, right_camera:<right_serial>]"
```

## Training-data compatibility

- **X3 (upstream)**: the 720×720 preview fisheye is geometrically an exact 4× downscale of the rear-lens stream in 5.7K30 `.insv` recordings (scale 0.2503, rotation ≤ 0.04°).
- **X6**: the rear-lens stream is the raw unstitched `1024×1024` circular fisheye cropped from the 360 `2048×1024` preview. For policy input, `reduce_frame(image, 256)` applies an exact integer 4× block mean + inscribed disc mask (matching `specialist_camera.image.to_image`), producing `256×256` without float resampling.

## Consumer & Operational Notes

- All ROS topics publish `RELIABLE` (compatible with both reliable and best-effort subscribers).
- Software decoder pinning: on ROS `ffmpeg_image_transport` subscribers, pin the software decoder to avoid full-range color shifts through hardware decoders (`h264` on X3, `hevc` on X6).
- CameraSDK 2.2.4 downloads the camera's `/CONF` capability table into `./jsons/` in the current working directory on open (`jsons/` is gitignored here).
- After an unclean shutdown or rapid reconnect, some Insta360 cameras need ~60–90 s of idle settle time (or a power cycle after `SIGKILL`) before accepting a new session.

## Profiling latency (no ROS required)

`insta360_driver.latency` measures glass-to-visible latency using fullscreen ArUco markers (`DICT_4X4_250`) through `ThreadedSource` (pull thread + block-mean reduction + newest-frame slot):

```bash
# Insta360 X3 (720 -> 240, exact 3x block mean)
uv run --group bench python -m insta360_driver.latency --mode 720 --size 240

# Insta360 X6 (1024 -> 256, exact 4x block mean)
uv run --group bench python -m insta360_driver.latency --mode 1024 --size 256

# No reduction
uv run --group bench python -m insta360_driver.latency --mode 1024 --size 0
```

See upstream [specialist-ai/insta360_driver](https://github.com/specialist-ai/insta360_driver) for detailed X3 ROS + Python ArUco latency benchmarks (`~154 ms` median glass-to-visible, `~5.9 ms` host-side `arrival -> visible`). C++ ROS benchmark tools live in `test/` and are off by default (`-DINSTA360_BUILD_BENCHMARKS=ON`, requires OpenCV).

## License

MIT — see [LICENSE](LICENSE). Original copyright (c) 2026 Hybrid Robotics ([specialist-ai/insta360_driver](https://github.com/specialist-ai/insta360_driver)). Insta360 CameraSDK is licensed separately by Arashi Vision Inc. (Insta360) and is not distributed with this repository.
