# GC0308 extended controls

An independent extension to the existing esp_cam_sensor 2.6.0 / esp_video 2.5.0 driver.
No second SCCB/I2C handle and no automatic light-based camera correction.

## API
- Read page-0 registers, average luminance (D4), AEC target (D3), AEC enable (D2 bit 7).
- Global gain (50, Q2.4), AEC pre/post gain ceilings (EF/EE).
- Exposure in line units (03 low four bits: high, 04: low). Manual writes require AEC off.
- Read/restore the exposed settings. Restore is sequential and reports the first failure; after an error settings may be partially applied. Not a full sensor snapshot. Exposure is not manually restored with AEC on.
- Get/enumerate sensor formats and select QVGA (320x240) or VGA (640x480), retaining pixel format, interface and XCLK.
- Read-only page-0 color diagnostics (ISP 20/21, AWB 22 and 5A–5C, output 24, interpolation 68, edge 73/77, metering F7/F8, orientation 14). Only the existing page-select operation is written. When sensor log collection is enabled, diagnostics are sampled at its configured interval under the existing camera lease and logged as a separate [SENSOR] color line. Failure does not affect mode switching, camera initialization or normal measurements.
- VGA CFA workaround: after STREAMON (sensor out of analog standby), before exposing the first frame after boot, resolution change/rollback or stream recovery, verify page-0 CISCTL_Mode1 (0x14) bits 5:4 and restore to 0x10 only if needed; preserve all other bits, including mirror/flip. Retry once after 70 ms on failure; defer that capture if still unverified and retry on the next request. After verification discard two queued/transitional frames once, retaining the pending check until a complete capture succeeds. QVGA and steady-state capture are unchanged. No soft reset, second I2C owner or other color/ISP register writes are added.
- All methods return zero or negative errno; read outputs are updated only on success.

## Integration contract
The caller supplies the existing GC0308 video fd and the existing camera capture recursive mutex. Hold the camera service lease and follow the established storage/camera lock ordering. Never create a second camera fd or call alongside an independent capture/control owner. The camera and mutex must outlive this object. Recreate the object after reopening the fd.
Used by the optional Stage1 sensor monitor through StackChanCamera::WithSensorControl. Sampling uses the existing storage/frame lock order and camera lease; busy cameras are skipped. Web settings apply while idle. AEC and manual exposure are independent of the target/gain override. Manual exposure is applied only with AEC off. Legacy settings_v1 is migrated on load; an inactive old manual exposure does not become enabled. New saves use settings_v2.

SelectResolutionBeforeBuffers is called only with buffers released and streaming stopped. Runtime changes use StackChanCamera::SetResolutionLocked and the shared EspVideo capture reconfiguration helper. The owner stops the stream, unmaps/releases buffers, selects the sensor mode, restores capture format and the actual AEC/target/gain/orientation settings, and re-allocates capture buffers. On failure it restores the original mode and stream; if rollback fails, capture is disabled. With CONFIG_SPIRAM, esp_video DVP frame storage and the existing RAW copy use PSRAM. Pending Web requests do not change transport limits until the actual captured dimensions change.
The two modes must be built into the sensor driver with compatible pixel format. If unavailable the selector returns an error; no fallback to another pixel layout. QVGA remains the fresh-build default; VGA UYVY is also enabled in sdkconfig.defaults. Existing generated sdkconfig may require enabling this mode via menuconfig. If switching fails, the previous format is reprogrammed; if rollback fails the pre-buffer hook refuses camera capture.
For example, UYVY QVGA 20fps and UYVY VGA 16fps require the corresponding CAMERA_GC0308_DVP_YUV422_320X240_20FPS and CAMERA_GC0308_DVP_YUV422_640X480_16FPS options, and an explicit default format selection before enabling both. YUV422 uses 153600 or 614400 bytes per raw frame respectively. QVGA remains 150ms send / 750ms result freshness; VGA uses 600ms send / 1200ms freshness. The server's 750ms incomplete-frame assembly lifetime and RTP format are unchanged. VGA uses the existing paced nonblocking sender, waits for the result before a subsequent frame, and backs off after local send failure. Validate capture, Wi-Fi throughput and actual server latency on hardware.

## References
- https://components.espressif.com/components/espressif/esp_video/versions/2.5.0/readme
- https://github.com/espressif/esp-video-components/tree/b15af0372a792a0ec86f4520775c254ae8fdc0d4/esp_cam_sensor/sensors/gc0308
- GC0308 datasheet, pages 10, 18, 25-26: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/K128%20CoreS3/GC0308.PDF
