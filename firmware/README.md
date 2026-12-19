
## Build

### Fetch Dependencies

```bash
python3 ./fetch_repos.py
```

### Tool Chains

[ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/index.html)

### Build

```bash
idf.py build
```

### Host-side tests

The host-side regression suite, including motion and conversation LED helpers,
can be tested without ESP-IDF hardware:

```bash
cmake -S tests -B build-host-tests
cmake --build build-host-tests
ctest --test-dir build-host-tests --output-on-failure
```

### Flash

```bash
idf.py flash
```

## Custom firmware (`budoux`)

This firmware integrates the `tts-sync` branch of
[keith-slim/xiaozhi-esp32](https://github.com/keith-slim/xiaozhi-esp32/tree/tts-sync)
and the `ja-localization` branch of
[keith-slim/stackchan-ai-server](https://github.com/keith-slim/stackchan-ai-server/tree/ja-localization).
The dependency revision in [repos.json](repos.json) is authoritative.
Do not independently advance the firmware's nested voice checkout to a newer
branch head.

### Updating an existing checkout

Run from the firmware directory with the ESP-IDF v6.1 development environment
configured:

```powershell
git pull --ff-only origin budoux
python fetch_repos.py
idf.py build
idf.py flash
```

The dependency script refuses a dirty pinned checkout or a non-fast-forward
update. Preserve local changes and inspect the history instead of forcing it.
Documentation-only commits do not require rebuilding or updating dependencies.

### Wake-word audio path and reply handoff

microWakeWord-only **idle** standby with no queued or in-flight playback
disables AFE echo cancellation (AEC). Standalone speech, notification playback,
WakeNet (including fallback), and active conversation processing retain their
previous AEC policy. The policy is re-evaluated when the playback/idle state
changes even if the wake detector stays enabled. The detector receives the AFE's
mono PCM, not raw I2S microphone samples. The stored conversation AEC setting,
wake model, gain, threshold and trainer are unchanged.

A locally accepted wake reply is handed off to the existing conversation
action only after all of that reply's PCM has been submitted to the codec
under the same playback generation. A decoder reset, discarded queue or partial
reply is not successful playback: the existing failure cleanup returns to
standby. The existing no-reply setting and fallback when a reply cannot be
started are unchanged. The event log records the reason for this fallback
(`kind=wake_reply phase=fallback`) separately from successful playback
and handoff.

Host regression tests cover the 32 AEC policy combinations and local reply
completion, cancellation, partial output and generation mismatches.
ESP-IDF build, physical speaker playback, detector noise and real-world
false-trigger behavior still require device verification.

### Per-device Gemini Live model and voice

In the CoreS3 settings Web UI, open **デバイス・AI** and find **Gemini Live
デバイス別モデル・音声**. Enter the normal AI-Server management Web UI URL
and its management Settings token (not the conversation/OTA URL or device
connection token), then select **モデル・音声を取得**. You can choose a model
from Google's Live catalog (or the server's fallback catalog), one of the
14 female / 16 male voices with Japanese descriptions, or inherit either
shared setting (**共通設定に従う**). **AI-Serverへ保存** writes only this device's
`gemini_model` and `gemini_voice` overrides, preserving its VAD, prompt and other
profile settings. Changes take effect on the next conversation session or
reconnection when the provider is Gemini. Device-Id is read from this CoreS3;
the browser retains a previously configured model even if it is not in the
catalog. The fallback list is not a guarantee of Google model availability.

This requires the AI-Server `ja-localization` branch at
[`2a92be1`](https://github.com/keith-slim/stackchan-ai-server/commit/2a92be156084a0e7fbaa510128c5bfb16355e9dc)
or a compatible later revision, with a management Settings token configured.
The browser calls the dedicated Bearer-authenticated endpoint directly; it
retains only the management URL, not the token, in local storage. No API key or
management token is sent to or persisted by the firmware. HTTPS is recommended
for the management URL; the browser must be able to reach that URL directly.
A missing or rejected management token cannot be replaced by a device token.

### Speech and audio lifecycle

Normal conversation, autonomous speech, wake greetings and sleep sounds use
the existing managed speech/transport paths. Exact event receipts and generation
checks distinguish queued, connecting, playing, draining and terminal events.
Wake cleanup keeps its exclusions until the wake event has retired. Quiet mode
continues to suppress autonomous speech without blocking explicit conversation.
RTP and perception are separate from the voice runtime.

The pinned runtime implements PCM/resampler and outgoing Opus buffer reuse,
targeted queue notifications, bounded send dispatch (up to eight packets or
a 10 ms soft budget), adjacent playback-progress coalescing, and asynchronous
WebSocket opening for StackChan. Connection workers prefer PSRAM stacks; a
synchronous fallback remains if worker allocation fails. The TCP connect and
physical close operations are not guaranteed to be instantly cancelable.
The main audio queue capacities and Opus frame duration are unchanged.

### Conversation LED arbitration

- When the conversation cannot acquire the lighting resource, it keeps only
  the newest solid or random LED request and retries through the existing
  periodic update (at least 100 ms between attempts, subject to update cadence).
  No extra timer or task is introduced. A Web random test is suspended while
  the conversation request is pending.
- Base-colour animations and fades no longer remove the conversation layer:
  the fixed green listening indication remains until it is explicitly released
  or replaced. Explicit manual/SETUP/Web colour changes cancel the layer and
  pending requests; the existing sleep blackout remains the highest layer.
- Ending the conversation releases the layer and discards pending requests.
  Shutdown also cancels any pending retry, so an old colour cannot reappear
  after it is no longer needed.

The event log includes `[LED] phase=deferred` (lighting resource busy),
`phase=applied`, `phase=recovered`, `phase=release` and `phase=cancel` (shutdown).
Successful application/recovery records the requested colour/mode and elapsed
milliseconds. These events describe the controller, not a physical LED sensor.

Host regression tests `conversation_lighting_request_test` and `random_led_test`
passed for the retry, replacement/cancellation, fade and sleep-blackout cases.
The corresponding ESP-IDF build and physical LED behaviour must still be verified.
The LED fix is firmware-only; it does not require an AI-Server update.

### Dream remarks (Gemini Live)

- A nap records at most one eligible completed dream/sleep-talk pair. The motif
  is fixed when sleep talk is requested; the actual transcript is tied to the
  exact successful playback receipt. Dreamless or failed sleep talk is not
  substituted for the saved pair.
- Only natural timer wake from a nap is eligible, with a configured timer
  greeting and quiet mode inactive. The conditional selection probability is
  30%, not 30% of all naps.
- The existing follow-up lifecycle waits for successful wake greeting,
  completion of wake cleanup and subtitle presentation, then two seconds of
  idle time. Interruption, quiet mode, unsuccessful parent speech or timeout
  cancels the follow-up.
- Send `dream_remark` through the normal `speak` request with context such as
  `夢：プリン\n寝言：もうひとくちだけ……`. The server generates a short
  new remark from both fields rather than reading a fixed sentence.
- Transcript and queued dream context use bounded PSRAM storage; no new
  dedicated worker or large resident internal-RAM text buffer is needed.
  The existing 512-byte wire limit applies to the entire UTF-8 context.
  Missing/oversize context or PSRAM allocation failure skips the remark rather
  than falling back to internal RAM or inventing a transcript.

The AI server must include dream-generation support from commit
[`884e210`](https://github.com/keith-slim/stackchan-ai-server/commit/884e210004820ad7de831ddc9c4be4aa2ef100c9)
(or a compatible later revision). If that version is already deployed, no
server update is required for this firmware change.

### Subtitles / speech bubbles

The first TTS phrase is displayed on receipt of `tts/sentence_start` text
rather than waiting for a PCM progress tick. Later pages remain synchronized
to PCM progress and phrase boundaries. A first page displayed before SPEAKING
is preserved on the state transition, not queued again for playback or review.
The post-speech review retains only unread pages and the last displayed page
for its reading interval. Dream context is input to Gemini Live, not a
locally displayed fixed remark.

### Diagnostics and regression checks

Inspect grouped speech events and `[SPEECH]`, `[SUBTITLE]`, `[WS_CONNECT]`,
`[LED]` and audio/memory diagnostics for connection, playback and cleanup. A successful
request or server stream completion alone does not prove physical playback.
Check the exact event's terminal playback result.

After flashing, verify normal conversation, quiet mode, nap sleep talk,
timer/touch/wake-word wake, dream follow-up cancellation, first-page timing and
absence of duplicate subtitles. Also verify servo/face arbitration, camera/RTP
and long-running internal heap/maximum contiguous block. Host tests are not
a substitute for ESP-IDF builds or physical-device checks; no numerical RAM
or latency improvement is guaranteed by the refactor alone.

The dream-context test is part of the CMake host suite above. The additional
`dream_remark_memory_test.cpp` is a standalone host regression test using
test-only PSRAM allocation stubs (not yet registered in CTest). With a host
G++ compiler and the pinned dependency fetched, run from `firmware`:

```bash
g++ -std=c++17 -pthread -Itests/dream_remark_stubs -Imain -Ixiaozhi-esp32/main tests/dream_remark_memory_test.cpp -o dream_remark_memory_test
./dream_remark_memory_test
```

### Voice photo recognition (Gemini Live)

The self-hosted camera voice command reuses the existing
`self.camera.take_photo` MCP tool. ESP32 JPEG capture/upload comes from
`xiaozhi-esp32` (`tts-sync`), and image recognition and spoken results
come from `stackchan-ai-server` (`ja-localization`).

For this feature, update both dependencies **before** flashing this firmware.
The AI server advertises a session-limited image endpoint during MCP
initialization, so the firmware does not need a separately configured
camera-recognition URL or an additional open LAN port. The existing camera,
speech, subtitle and local SD paths remain separate.

Verification after deployment:
1. Wake the robot and say 「写真を撮って」, then confirm the shutter fires.
2. Check the AI-server `[VISION]` logs for initialization, recognition and
   a reply sent to Gemini Live. A tool send log alone is **not** proof of capture.
3. Confirm the robot speaks its image description and displays the subtitle.
4. Check a camera/HTTP failure does not claim an image was recognized.
5. Regression-check normal conversation, servo, LED, quiet mode and camera
   streaming. This requires a physical device; a source commit is not a test.

## Tracking video transport (MJPEG)

Face tracking uses RTP/MJPEG only (RFC 2435, PT 26, baseline YUV420, explicit 8-bit quantization tables). JPEG quality (1–100, default 75) is saved independently of frame rate and resolution and takes effect on the next capture. Existing video settings retain their JPEG quality; any former RAW selection is ignored. Update stackchan-perception first. JPEG uses esp_new_jpeg 1.0.2 after releasing the camera/SD locks; UYVY/YUYV is encoded directly, with PSRAM buffers and no second encoding task. Unsupported JPEG headers or encoding errors drop the frame; no uncompressed transport fallback. Existing freshness and UDP send budgets remain unchanged. Compare [TRACK_JPEG] (raw bytes, scan bytes, encoding ms) with [TRACK_SEND], [TRACK_RTP], audio and heap diagnostics. Browser monitor rendering, camera color correction and ordinary photo capture remain unchanged.

Host packetizer test: `g++ -std=c++17 firmware/tests/rtp_jpeg_packetizer_test.cpp -o rtp_jpeg_test && ./rtp_jpeg_test`.
