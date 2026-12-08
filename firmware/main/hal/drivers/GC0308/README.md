# GC0308 extended controls

An independent extension to the existing esp_cam_sensor 2.6.0 / esp_video 2.5.0 driver.
No second SCCB/I2C handle and no automatic light-based camera correction.

## API
- Read page-0 registers, average luminance (D4), AEC target (D3), AEC enable (D2 bit 7).
- Global gain (50, Q2.4), AEC pre/post gain ceilings (EF/EE).
- Exposure in line units (03 low four bits: high, 04: low). Manual writes require AEC off.
- Read/restore the exposed settings. Restore is sequential and reports the first failure; after an error settings may be partially applied. Not a full sensor snapshot. Exposure is not manually restored with AEC on.
- Get/enumerate sensor formats and select QVGA (320x240) or VGA (640x480), retaining pixel format, interface and XCLK.
- All methods return zero or negative errno; read outputs are updated only on success.

## Integration contract
The caller supplies the existing GC0308 video fd and the existing camera capture recursive mutex. Hold the camera service lease and follow the established storage/camera lock ordering. Never create a second camera fd or call alongside an independent capture/control owner. The camera and mutex must outlive this object. Recreate the object after reopening the fd.
Used by the optional Stage1 sensor monitor through StackChanCamera::WithSensorControl. Sampling uses the existing storage/frame lock order and camera lease; busy cameras are skipped. Web manual overrides apply while idle and are restored when disabled.

Resolution selection is only for initial setup, before VIDIOC_REQBUFS and STREAMON.
The owner must subsequently read the video format, allocate correctly sized buffers and update all frame metadata. Runtime switching is intentionally not implemented.
The two modes must be built into the sensor driver with compatible pixel format. If unavailable the selector returns an error; no fallback to another pixel layout. QVGA remains the fresh-build default; VGA UYVY is also enabled in sdkconfig.defaults. Existing generated sdkconfig may require enabling this mode via menuconfig. If switching fails, the previous format is reprogrammed; if rollback fails the pre-buffer hook refuses camera capture.
For example, UYVY QVGA 20fps and UYVY VGA 16fps require the corresponding CAMERA_GC0308_DVP_YUV422_320X240_20FPS and CAMERA_GC0308_DVP_YUV422_640X480_16FPS options, and an explicit default format selection before enabling both. YUV422 uses 153600 or 614400 bytes per raw frame respectively. Validate capture and transport before switching the operational default.

## References
- https://components.espressif.com/components/espressif/esp_video/versions/2.5.0/readme
- https://github.com/espressif/esp-video-components/tree/b15af0372a792a0ec86f4520775c254ae8fdc0d4/esp_cam_sensor/sensors/gc0308
- GC0308 datasheet, pages 10, 18, 25-26: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/K128%20CoreS3/GC0308.PDF
