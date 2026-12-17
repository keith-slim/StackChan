#include <sdkconfig.h>
#if CONFIG_WAKE_WORD_SWITCHING
#include "micro_wake_word.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <atomic>
#include <frontend.h>
#include <frontend_util.h>
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_resource_variable.h"

namespace micro_wake_word {
namespace {
constexpr char TAG[] = "MICRO_WAKE";
constexpr uint32_t Magic = 0x3157574d; // MWW1, written last
constexpr size_t SlotBytes = 128 * 1024;
constexpr size_t HeaderBytes = 4096;
constexpr size_t TensorBytes = 256 * 1024;
constexpr size_t MinTensorBytes = 64 * 1024;
constexpr uint32_t InitStackBytes = 16 * 1024;
constexpr uint32_t WarmupFrames = 100;
constexpr uint32_t TraceMagic = 0x4d575733;
enum TraceStage : uint32_t { Idle, ReadModel, Validate, Allocate, Prepare, Frontend,
    TestInvoke, ResetState, ProcessAudio, Invoke, ReleaseModel, RegisterModel };
RTC_NOINIT_ATTR volatile uint32_t trace_magic, trace_phase, trace_boot, trace_blocked, trace_active;
std::atomic<bool> blocked{false};
void trace(TraceStage phase) { trace_phase = phase; }
struct TraceScope {
    explicit TraceScope(TraceStage phase) { trace(phase); }
    ~TraceScope() { trace(Idle); }
};
const char *phase_name(uint32_t phase) {
    switch (phase) {
    case ReadModel: return "read model";
    case Validate: return "validate model";
    case Allocate: return "allocate arenas";
    case Prepare: return "AllocateTensors";
    case Frontend: return "frontend init";
    case TestInvoke: return "test Invoke";
    case ResetState: return "reset state";
    case ProcessAudio: return "audio frontend";
    case Invoke: return "streaming Invoke";
    case ReleaseModel: return "release model";
    case RegisterModel: return "register model";
    default: return "none";
    }
}
constexpr size_t VariableBytes = 16 * 1024;
struct Header {
    uint32_t magic, generation, size, checksum;
    char name[NameBytes];
    uint32_t header_checksum;
};
static_assert(sizeof(Header) < HeaderBytes);
static_assert(MaxModelBytes <= SlotBytes - HeaderBytes);
std::mutex storage_mutex;
// Serializes Feed (AFE task) against Load/Release (Web/switch task).
std::mutex engine_mutex;

uint32_t checksum(const void *data, size_t size) {
    uint32_t h = 2166136261U;
    auto *p = static_cast<const uint8_t *>(data);
    while (size--) h = (h ^ *p++) * 16777619U;
    return h;
}
bool valid_name(const char *name) {
    if (!name || !name[0] || strnlen(name, NameBytes) == NameBytes) return false;
    for (auto *p = reinterpret_cast<const uint8_t *>(name); *p; ++p)
        if (*p < 0x20 || *p == 0x7f) return false;
    return true;
}
const esp_partition_t *partition() {
    const auto *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                             ESP_PARTITION_SUBTYPE_ANY, "wake_custom");
    return p && p->size >= 2 * SlotBytes ? p : nullptr;
}
bool read_header(const esp_partition_t *p, unsigned slot, Header &h) {
    return esp_partition_read(p, slot * SlotBytes, &h, sizeof(h)) == ESP_OK &&
        h.magic == Magic && h.generation && h.size && h.size <= MaxModelBytes &&
        h.header_checksum == checksum(&h, offsetof(Header, header_checksum)) && valid_name(h.name);
}
int latest(const esp_partition_t *p, Header (&h)[2]) {
    const bool a = read_header(p, 0, h[0]), b = read_header(p, 1, h[1]);
    if (!a && !b) return -1;
    if (!a) return 1;
    if (!b) return 0;
    return static_cast<int32_t>(h[1].generation - h[0].generation) > 0 ? 1 : 0;
}
void info_from(const Header &h, Info &info) {
    std::memcpy(info.name, h.name, NameBytes);
    info.size = h.size;
    info.generation = h.generation;
}
struct Free { void operator()(uint8_t *p) const { heap_caps_free(p); } };
using Buffer = std::unique_ptr<uint8_t, Free>;
Buffer allocate(size_t bytes) {
    return Buffer(static_cast<uint8_t *>(heap_caps_aligned_alloc(
        16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
}

// All recorder state is serialized by engine_mutex. No allocation or
// network I/O in the AFE task. A completed WAV remains immutable.
constexpr int64_t RecordingGapUs = 250000;
constexpr size_t RecordingReserveBytes = 1024 * 1024;
struct TrainingRecorder {
    Buffer bytes;
    LinearAudioCapture pcm;
    size_t target = 0;
    int64_t last_us = 0, deadline_us = 0;
    bool active = false, borrowed = false, rearm = false;
    const char* reason = "idle";
    void Clear() {
        bytes.reset(); pcm.Attach(nullptr, 0);
        target = 0; active = false; reason = "idle";
    }
    void Finish(const char* why) {
        if (!active) return;
        active = false; reason = why; rearm = true;
        if (pcm.Size()) WriteWavHeader(bytes.get(), pcm.Size());
        else { bytes.reset(); pcm.Attach(nullptr, 0); }
    }
    void Expire(int64_t now) {
        if (active && (now - last_us > RecordingGapUs || now > deadline_us))
            Finish("interrupted");
    }
    void Append(const int16_t* samples, size_t count, int64_t now) {
        if (!active) return;
        pcm.Append(samples, count); last_us = now;
        if (pcm.Full()) Finish("complete");
    }
};
TrainingRecorder recorder;

// Restrict the interpreter to streaming microWakeWord operations rather than
// linking every TFLite Micro kernel. Models with other operations are rejected.
bool register_ops(tflite::MicroMutableOpResolver<21> &r) {
    return r.AddCallOnce() == kTfLiteOk && r.AddVarHandle() == kTfLiteOk &&
        r.AddReshape() == kTfLiteOk && r.AddReadVariable() == kTfLiteOk &&
        r.AddStridedSlice() == kTfLiteOk && r.AddConcatenation() == kTfLiteOk &&
        r.AddAssignVariable() == kTfLiteOk && r.AddConv2D() == kTfLiteOk &&
        r.AddMul() == kTfLiteOk && r.AddAdd() == kTfLiteOk &&
        r.AddMean() == kTfLiteOk && r.AddFullyConnected() == kTfLiteOk &&
        r.AddLogistic() == kTfLiteOk && r.AddQuantize() == kTfLiteOk &&
        // TF 2.11 exports float resource variables even with int8 I/O.
        r.AddDequantize() == kTfLiteOk &&
        r.AddDepthwiseConv2D() == kTfLiteOk && r.AddAveragePool2D() == kTfLiteOk &&
        r.AddMaxPool2D() == kTfLiteOk && r.AddPad() == kTfLiteOk &&
        r.AddPack() == kTfLiteOk && r.AddSplitV() == kTfLiteOk;
}
class Engine {
public:
    ~Engine() {
        interpreter.reset();
        if (frontend_initialized) FrontendFreeStateContents(&frontend);
    }
    void Own(Buffer bytes) { model_bytes = std::move(bytes); }
    void EnableAudioCapture() {
        capture_buffer = allocate(CaptureSamples * sizeof(int16_t));
        capture.Attach(reinterpret_cast<int16_t *>(capture_buffer.get()));
        metrics.capture_available = capture.Available();
    }
    size_t CopyRecentAudio(int16_t *samples, size_t capacity) const {
        return capture.Copy(samples, capacity);
    }
    esp_err_t Init(const uint8_t *bytes, size_t size, size_t capacity, const char **detail = nullptr) {
        // Static stage descriptions stay valid after a failed candidate is freed.
        const auto stage = [detail](const char *name) { if (detail) *detail = name; };
        stage("FlatBuffer");
        trace(Validate);
        flatbuffers::Verifier verifier(bytes, size);
        if (!tflite::VerifyModelBuffer(verifier)) return ESP_ERR_INVALID_ARG;
        const auto *model = tflite::GetModel(bytes);
        stage("schema / operator resolver");
        if (model->version() != TFLITE_SCHEMA_VERSION || !model->subgraphs() ||
            model->subgraphs()->size() == 0 || !register_ops(resolver)) return ESP_ERR_NOT_SUPPORTED;
        stage("graph input/output count");
        auto *graph = model->subgraphs()->Get(0);
        if (!graph || !graph->inputs() || !graph->outputs() ||
            graph->inputs()->size() != 1 || graph->outputs()->size() != 1)
            return ESP_ERR_NOT_SUPPORTED;
        stage("tensor / variable arena allocation");
        trace(Allocate);
        arena = allocate(capacity);
        metrics.arena_capacity = capacity;
        variables = allocate(VariableBytes);
        if (!arena || !variables) return ESP_ERR_NO_MEM;
        auto *allocator = tflite::MicroAllocator::Create(variables.get(), VariableBytes);
        if (!allocator) return ESP_ERR_NO_MEM;
        resources = tflite::MicroResourceVariables::Create(allocator, 20);
        if (!resources) return ESP_ERR_NO_MEM;
        stage("interpreter allocation");
        interpreter.reset(new(std::nothrow) tflite::MicroInterpreter(
            model, resolver, arena.get(), capacity, resources));
        if (!interpreter) return ESP_ERR_NO_MEM;
        stage("AllocateTensors");
        trace(Prepare);
        if (interpreter->AllocateTensors() != kTfLiteOk) return ESP_ERR_NOT_SUPPORTED;
        metrics.arena_used = interpreter->arena_used_bytes();
        stage("tensor shape / quantization");
        input = interpreter->input(0);
        output = interpreter->output(0);
        if (!input || !output || !input->dims || !output->dims ||
            input->type != kTfLiteInt8 || input->dims->size != 3 ||
            input->dims->data[0] != 1 || input->dims->data[1] != 1 ||
            input->dims->data[2] != 40 || input->bytes != 40 ||
            output->type != kTfLiteUInt8 || output->dims->size != 2 ||
            output->dims->data[0] != 1 || output->dims->data[1] != 1 || output->bytes != 1 ||
            !std::isfinite(input->params.scale) || input->params.scale <= 0 ||
            !std::isfinite(output->params.scale) || output->params.scale <= 0 ||
            input->params.zero_point < -128 || input->params.zero_point > 127 ||
            output->params.zero_point < 0 || output->params.zero_point > 255)
            return ESP_ERR_NOT_SUPPORTED;

        // Match microwakeword.feature_generation (d0ef708), not the 10ms v2 frontend.
        stage("audio frontend");
        trace(Frontend);
        FrontendConfig config{};
        FrontendFillConfigWithDefaults(&config);
        config.window.size_ms = 30;
        config.window.step_size_ms = 20;
        config.filterbank.num_channels = 40;
        config.filterbank.lower_band_limit = 125;
        config.filterbank.upper_band_limit = 7500;
        config.noise_reduction.min_signal_remaining = 0.05f;
        config.pcan_gain_control.enable_pcan = true;
        frontend_initialized = true;
        if (!FrontendPopulateState(&config, &frontend, 16000)) return ESP_ERR_NO_MEM;

        // Smoke-test the uploaded graph before committing it to Flash.
        stage("first Invoke");
        trace(TestInvoke);
        std::memset(input->data.int8, static_cast<uint8_t>(input->params.zero_point), input->bytes);
        if (interpreter->Invoke() != kTfLiteOk) return ESP_ERR_NOT_SUPPORTED;
        stage("streaming state reset");
        const auto result = Reset();
        if (result == ESP_OK) stage(nullptr);
        return result;
    }
    esp_err_t Reset() {
        if (!interpreter || !frontend_initialized) return ESP_ERR_INVALID_STATE;
        trace(ResetState);
        // MicroInterpreter::Reset already resets resource variables.
        if (interpreter->Reset() != kTfLiteOk) return ESP_FAIL;
        FrontendReset(&frontend);
        scores.fill(0);
        next = used = 0;
        metrics.warmup_remaining = WarmupFrames;
        metrics.score = metrics.average = 0;
        ++metrics.resets;
        return ESP_OK;
    }
    esp_err_t Feed(const int16_t *samples, size_t count, float threshold, bool &detected,
                   bool training_recording) {
        detected = false;
        const int64_t now = esp_timer_get_time();
        // Do not splice together speech across a long pause in detector input.
        // Keep the last captured phrase available during the pause itself.
        if (count && metrics.last_feed_us >= 0 && now - metrics.last_feed_us > 250000) {
            capture.Clear();
            metrics.captured_samples = 0;
        }
        metrics.ObserveInput(samples, count, threshold, now);
        while (count) {
            size_t consumed = 0;
            trace(ProcessAudio);
            auto feature = FrontendProcessSamples(&frontend, samples, count, &consumed);
            if (!consumed || consumed > count) return ESP_FAIL;
            capture.Append(samples, consumed);
            if (training_recording) recorder.Append(samples, consumed, now);
            metrics.captured_samples = static_cast<uint32_t>(capture.Size());
            samples += consumed;
            count -= consumed;
            if (!feature.size) continue;
            if (feature.size != 40) return ESP_FAIL;
            for (size_t i = 0; i < 40; ++i) {
                // Training feature = raw frontend uint16 * 0.0390625.
                // Use the uploaded tensor quantization (round-to-nearest-even).
                const float q = feature.values[i] * 0.0390625f / input->params.scale
                    + input->params.zero_point;
                input->data.int8[i] = static_cast<int8_t>(
                    std::nearbyint(std::clamp(q, -128.0f, 127.0f)));
            }
            trace(Invoke);
            const auto started = esp_timer_get_time();
            if (interpreter->Invoke() != kTfLiteOk) return ESP_FAIL;
            metrics.last_invoke_us = esp_timer_get_time();
            metrics.invoke_us = static_cast<uint32_t>(metrics.last_invoke_us - started);
            metrics.max_invoke_us = std::max(metrics.max_invoke_us, metrics.invoke_us);
            ++metrics.frames;
            metrics.score = (static_cast<int>(output->data.uint8[0]) - output->params.zero_point)
                * output->params.scale;
            metrics.peak = std::max(metrics.peak, metrics.score);
            scores[next] = metrics.score;
            // Like ESPHome, require low-score frames before rearming after reset.
            const bool warming = metrics.warmup_remaining != 0;
            if (warming && metrics.score < threshold) --metrics.warmup_remaining;
            next = (next + 1) % scores.size();
            if (used < scores.size()) ++used;
            if (used == scores.size()) {
                float sum = 0;
                for (float score : scores) sum += score;
                metrics.average = sum / scores.size();
                metrics.ObserveAverage(warming);
                if (!training_recording && !warming && metrics.average >= threshold) {
                    ++metrics.detections;
                    metrics.last_detection_us = metrics.last_invoke_us;
                    detected = true;
                    break;
                }
            }
        }
        return ESP_OK;
    }
    Info info{};
    Metrics metrics{};
private:
    Buffer model_bytes, arena, variables, capture_buffer;
    AudioCapture capture;
    tflite::MicroMutableOpResolver<21> resolver;
    tflite::MicroResourceVariables *resources = nullptr;
    std::unique_ptr<tflite::MicroInterpreter> interpreter;
    TfLiteTensor *input = nullptr, *output = nullptr;
    FrontendState frontend{};
    bool frontend_initialized = false;
    std::array<float, 5> scores{};
    size_t next = 0, used = 0;
};
// Run allocation, frontend setup and the smoke test outside the caller's 8KiB stack.
// The worker never reads/writes Flash. The caller retains model bytes until it exits.
struct InitJob {
    const uint8_t *data;
    size_t size;
    std::unique_ptr<Engine> candidate;
    const char *detail = "initialization task";
    esp_err_t result = ESP_ERR_NO_MEM;
    SemaphoreHandle_t done;
};
void init_worker(void *arg) {
    auto &job = *static_cast<InitJob *>(arg);
    for (size_t capacity = MinTensorBytes; capacity <= TensorBytes; capacity *= 2) {
        job.candidate.reset(new(std::nothrow) Engine);
        if (!job.candidate) { job.detail = "engine allocation"; break; }
        job.result = job.candidate->Init(job.data, job.size, capacity, &job.detail);
        if (job.result == ESP_OK) {
            job.candidate->metrics.init_stack_free = uxTaskGetStackHighWaterMark(nullptr);
            break;
        }
        job.candidate.reset();
        // Only retry allocation/prepare failures, not invalid models or frontend/inference errors.
        if (!job.detail || std::strcmp(job.detail, "AllocateTensors") != 0) break;
    }
    xSemaphoreGive(job.done);
    // The caller waits for suspension before deleting this task. No further job accesses.
    vTaskSuspend(nullptr);
}
esp_err_t initialize(const uint8_t *data, size_t size, std::unique_ptr<Engine> &candidate,
                     const char **detail = nullptr) {
    TraceScope scope(Validate);
    StaticSemaphore_t storage{};
    auto done = xSemaphoreCreateBinaryStatic(&storage);
    if (!done) return ESP_ERR_NO_MEM;
    InitJob job{data, size, {}, "initialization task", ESP_ERR_NO_MEM, done};
    // PSRAM stack: internal RAM is scarce on this board.
    auto *stack = static_cast<StackType_t *>(
        heap_caps_malloc(InitStackBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    auto *tcb = static_cast<StaticTask_t *>(
        heap_caps_malloc(sizeof(StaticTask_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!stack || !tcb) {
        if (stack) heap_caps_free(stack);
        if (tcb) heap_caps_free(tcb);
        vSemaphoreDelete(done);
        if (detail) *detail = job.detail;
        return ESP_ERR_NO_MEM;
    }
    TaskHandle_t task = xTaskCreateStaticPinnedToCore(
        init_worker, "mww_init", InitStackBytes / sizeof(StackType_t), &job,
        tskIDLE_PRIORITY + 1, stack, tcb, xPortGetCoreID());
    if (!task) {
        heap_caps_free(stack);
        heap_caps_free(tcb);
        vSemaphoreDelete(done);
        if (detail) *detail = job.detail;
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(done, portMAX_DELAY);
    // The semaphore can wake the caller before the worker has returned from Give().
    // Wait for a definite suspended state before releasing its task/stack and semaphore.
    while (eTaskGetState(task) != eSuspended) vTaskDelay(1);
    vTaskDelete(task);
    heap_caps_free(stack);
    heap_caps_free(tcb);
    vSemaphoreDelete(done);
    if (detail) *detail = job.detail;
    candidate = std::move(job.candidate);
    return job.result;
}
std::unique_ptr<Engine> engine;
const Info empty_info{};

esp_err_t read_engine(const esp_partition_t *p, unsigned slot, const Header &h,
                      std::unique_ptr<Engine> &candidate) {
    TraceScope scope(ReadModel);
    auto bytes = allocate(h.size);
    if (!bytes) return ESP_ERR_NO_MEM;
    auto err = esp_partition_read(p, slot * SlotBytes + HeaderBytes, bytes.get(), h.size);
    if (err != ESP_OK) return err;
    if (checksum(bytes.get(), h.size) != h.checksum) return ESP_ERR_INVALID_CRC;
    const char *detail = nullptr;
    err = initialize(bytes.get(), h.size, candidate, &detail);
    if (err == ESP_OK) {
        candidate->Own(std::move(bytes));
        info_from(h, candidate->info);
    } else {
        ESP_LOGW(TAG, "model init failed: %s (%s)", esp_err_to_name(err), detail ? detail : "unknown");
        candidate.reset();
    }
    return err;
}
}

bool Registered(Info &info) {
    std::lock_guard<std::mutex> lock(storage_mutex);
    const auto *p = partition();
    Header h[2]{};
    const int slot = p ? latest(p, h) : -1;
    info = {};
    if (slot < 0) return false;
    info_from(h[slot], info);
    return true;
}

esp_err_t Register(const char *name, const uint8_t *data, size_t size, const char **detail) {
    if (detail) *detail = "name / file size";
    if (!valid_name(name) || !data || size < 16 || size > MaxModelBytes) return ESP_ERR_INVALID_ARG;
    if (detail) *detail = "Flash partition";
    const auto *p = partition();
    if (!p) return ESP_ERR_NOT_FOUND;
    if (detail) *detail = "model buffer allocation";
    // The HTTP receiver passes an aligned buffer and retains it until validation finishes.
    // The probe borrows it instead of allocating a second complete copy.
    if (reinterpret_cast<uintptr_t>(data) % 16 != 0) return ESP_ERR_INVALID_ARG;
    {
        std::unique_ptr<Engine> candidate;
        const auto err = initialize(data, size, candidate, detail);
        if (err != ESP_OK) return err;
        ESP_LOGI(TAG, "register probe arena=%u/%u init stack=%u", static_cast<unsigned>(candidate->metrics.arena_used), static_cast<unsigned>(candidate->metrics.arena_capacity), static_cast<unsigned>(candidate->metrics.init_stack_free));
    }
    TraceScope scope(RegisterModel);
    std::lock_guard<std::mutex> lock(storage_mutex);
    Header previous[2]{};
    const int old = latest(p, previous);
    const unsigned slot = old < 0 ? 0 : 1 - old;
    Header h{};
    h.magic = Magic;
    h.generation = old < 0 ? 1 : previous[old].generation + 1;
    if (!h.generation) h.generation = 1;
    h.size = size;
    h.checksum = checksum(data, size);
    std::strncpy(h.name, name, NameBytes - 1);
    h.header_checksum = checksum(&h, offsetof(Header, header_checksum));
    const size_t offset = slot * SlotBytes;
    if (detail) *detail = "Flash erase";
    auto err = esp_partition_erase_range(p, offset, SlotBytes);
    if (err == ESP_OK) {
        if (detail) *detail = "Flash model write";
        err = esp_partition_write(p, offset + HeaderBytes, data, size);
    }
    // Commit the header last; interrupted upload cannot supersede the old slot.
    if (err == ESP_OK) {
        if (detail) *detail = "Flash header write";
        err = esp_partition_write(p, offset, &h, sizeof(h));
    }
    if (err == ESP_OK && detail) *detail = nullptr;
    return err;
}

esp_err_t Load() {
    std::lock_guard<std::mutex> lock(storage_mutex);
    const auto *p = partition();
    Header h[2]{};
    const int slot = p ? latest(p, h) : -1;
    if (slot < 0) return ESP_ERR_NOT_FOUND;
    std::unique_ptr<Engine> candidate;
    auto err = read_engine(p, slot, h[slot], candidate);
    if (err != ESP_OK) {
        const unsigned other = 1 - slot;
        if (read_header(p, other, h[other])) {
            ESP_LOGW(TAG, "Latest model failed; trying previous slot");
            err = read_engine(p, other, h[other], candidate);
        }
    }
    if (err == ESP_OK) {
        // Optional diagnostics only. A failed PSRAM allocation must not fail Load.
        candidate->EnableAudioCapture();
        std::lock_guard<std::mutex> engine_lock(engine_mutex);
        recorder.Finish("interrupted");
        recorder.rearm = false; // new engine is already reset
        engine = std::move(candidate);
        trace_active = 1;
        const auto &m = engine->metrics;
        ESP_LOGI(TAG, "active model=%s arena=%u/%u init stack=%u", engine->info.name, static_cast<unsigned>(m.arena_used), static_cast<unsigned>(m.arena_capacity), static_cast<unsigned>(m.init_stack_free));
        ESP_LOGI(TAG, "internal free=%u largest=%u psram free=%u largest=%u", static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)), static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)), static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT)), static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT)));
        ESP_LOGI(TAG, "Ready: %s (%lu bytes)", engine->info.name,
                 static_cast<unsigned long>(engine->info.size));
    }
    return err;
}
void Release() {
    std::lock_guard<std::mutex> lock(engine_mutex);
    recorder.Finish("interrupted");
    recorder.rearm = false;
    if (engine) { TraceScope scope(ReleaseModel); engine.reset(); }
    trace_active = 0;
}
esp_err_t Reset() {
    std::lock_guard<std::mutex> lock(engine_mutex);
    TraceScope scope(ResetState);
    recorder.Finish("interrupted");
    recorder.rearm = false;
    return engine ? engine->Reset() : ESP_ERR_INVALID_STATE;
}
esp_err_t Feed(const int16_t *samples, size_t count, float threshold, bool &detected) {
    std::lock_guard<std::mutex> lock(engine_mutex);
    TraceScope scope(ProcessAudio);
    if (!engine) return ESP_ERR_INVALID_STATE;
    recorder.Expire(esp_timer_get_time());
    // Discard recognition state accumulated during recording before
    // returning to ordinary detection, including the normal warmup.
    if (recorder.rearm && !recorder.active) {
        recorder.rearm = false;
        if (engine->Reset() != ESP_OK) return ESP_FAIL;
    }
    const auto result = engine->Feed(samples, count, threshold, detected, recorder.active);
    if (result != ESP_OK) recorder.Finish("error");
    return result;
}
Metrics ActiveMetrics() { std::lock_guard<std::mutex> lock(engine_mutex); return engine ? engine->metrics : Metrics{}; }
size_t CopyRecentAudio(int16_t *samples, size_t capacity) {
    std::lock_guard<std::mutex> lock(engine_mutex);
    return engine ? engine->CopyRecentAudio(samples, capacity) : 0;
}
static bool RecordingCanStart(int64_t now) {
    return engine && engine->metrics.last_feed_us >= 0 &&
        now - engine->metrics.last_feed_us <= RecordingGapUs &&
        !recorder.active && !recorder.borrowed;
}
esp_err_t StartRecording(unsigned seconds) {
    if (seconds != 5 && seconds != 10 && seconds != 30 && seconds != 60)
        return ESP_ERR_INVALID_ARG;
    const size_t target = static_cast<size_t>(seconds) * 16000;
    const size_t bytes = WavHeaderBytes + target * sizeof(int16_t);
    {
        std::lock_guard<std::mutex> lock(engine_mutex);
        const auto now = esp_timer_get_time();
        recorder.Expire(now);
        if (!RecordingCanStart(now)) return ESP_ERR_INVALID_STATE;
    }
    // Preserve PSRAM headroom for the running application; never fall
    // back to internal RAM. Allocate outside the detector mutex.
    if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) <
        bytes + RecordingReserveBytes) return ESP_ERR_NO_MEM;
    auto buffer = allocate(bytes);
    if (!buffer) return ESP_ERR_NO_MEM;
    std::lock_guard<std::mutex> lock(engine_mutex);
    const auto now = esp_timer_get_time();
    if (!RecordingCanStart(now)) return ESP_ERR_INVALID_STATE;
    // Replace a previous recording only after the new allocation succeeds.
    recorder.Clear();
    recorder.bytes = std::move(buffer);
    recorder.pcm.Attach(reinterpret_cast<int16_t*>(recorder.bytes.get() + WavHeaderBytes), target);
    recorder.target = target;
    recorder.last_us = now;
    recorder.deadline_us = now + static_cast<int64_t>(seconds + 2) * 1000000;
    recorder.active = true;
    recorder.reason = "recording";
    return ESP_OK;
}
void StopRecording() {
    std::lock_guard<std::mutex> lock(engine_mutex);
    recorder.Finish("stopped");
}
esp_err_t DiscardRecording() {
    std::lock_guard<std::mutex> lock(engine_mutex);
    if (recorder.borrowed || recorder.active) return ESP_ERR_INVALID_STATE;
    recorder.Clear();
    return ESP_OK;
}
RecordingStatus GetRecordingStatus() {
    std::lock_guard<std::mutex> lock(engine_mutex);
    const auto now = esp_timer_get_time();
    recorder.Expire(now);
    return {recorder.pcm.Size(), recorder.target, recorder.active,
            !recorder.active && !recorder.borrowed && recorder.pcm.Size() != 0,
            RecordingCanStart(now), recorder.reason};
}
const uint8_t* BeginRecordingDownload(size_t &size) {
    std::lock_guard<std::mutex> lock(engine_mutex);
    size = 0;
    recorder.Expire(esp_timer_get_time());
    if (recorder.active || recorder.borrowed || !recorder.pcm.Size()) return nullptr;
    recorder.borrowed = true;
    size = WavHeaderBytes + recorder.pcm.Size() * sizeof(int16_t);
    return recorder.bytes.get();
}
void EndRecordingDownload(bool sent) {
    std::lock_guard<std::mutex> lock(engine_mutex);
    if (!recorder.borrowed) return;
    recorder.borrowed = false;
    // Free the large PSRAM buffer after successful transfer. Retain on
    // transport error so the user can retry.
    if (sent) recorder.Clear();
}
void ReportPreviousCrash(int reason) {
    const bool valid = trace_magic == TraceMagic && reason != ESP_RST_POWERON;
    const uint32_t phase = valid ? trace_phase : 0, boot = valid ? trace_boot : 0;
    const bool was_active = valid && trace_active == 1;
    const bool abnormal = reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
        reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT || reason == ESP_RST_BROWNOUT;
    // Even an asynchronous crash outside Invoke can be related to a custom model.
    // Conservatively return to the known-good detector without deleting the registration.
    const bool inhibit = valid && (trace_blocked == 1 || (abnormal && (phase || boot || was_active)));
    trace_magic = TraceMagic; trace_phase = 0; trace_boot = 0; trace_active = 0;
    trace_blocked = inhibit ? 1 : 0;
    blocked.store(inhibit);
    if (abnormal && (phase || boot || was_active))
        ESP_LOGW(TAG, "previous abnormal reset: reason=%d stage=%s boot=%u custom=%d", reason, phase_name(phase), static_cast<unsigned>(boot), static_cast<int>(was_active));
    if (inhibit) ESP_LOGW(TAG, "custom model boot blocked; falling back to WakeNet");
}
bool BootBlocked() { return blocked.load(); }
void ClearBootBlock() { trace_blocked = 0; blocked.store(false); }
void MarkBoot(uint32_t stage) { trace_boot = stage; }
bool Active() { std::lock_guard<std::mutex> lock(engine_mutex); return engine != nullptr; }
const Info &ActiveInfo() { return engine ? engine->info : empty_info; }
}

#endif  // CONFIG_WAKE_WORD_SWITCHING
