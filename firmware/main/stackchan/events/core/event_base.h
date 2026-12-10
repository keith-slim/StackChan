#pragma once
#include <cstddef>
#include <cstdint>

namespace stackchan::events {
using Type = uint16_t;
// Stable internal identifiers. They are not persisted setting values.
enum class EventType : Type {
    ManualSleep=1, WeatherSpeech, ConversationRemark, Monologue, Greeting,
    SleepTalk, Snore, DreamRemark, DrowsyReply, VoiceTest,
    Conversation, WakeReply, Notification, WakeReplyPreparation,
    Nap, NightSleep, WakeUp, Theatre, Gesture, PersonSearch, FaceTracking,
    GazeAversion, // retired: preserve persisted event type numbers
    IdleMotion, IdleExpression, TouchReaction, RgbTest, SetupQr, LowBattery, ImuShake
};
constexpr Type Id(EventType type) { return static_cast<Type>(type); }
inline constexpr size_t kEventCapacity = 32;
static_assert(Id(EventType::ImuShake) <= kEventCapacity);
using ResourceMask = uint32_t;
struct Token {
    Type type = 0;
    uint32_t generation = 0;
    explicit operator bool() const { return type && generation; }
    friend bool operator==(Token a, Token b) {
        return a.type == b.type && a.generation == b.generation;
    }
    friend bool operator!=(Token a, Token b) { return !(a == b); }
};
enum class Result : uint8_t { Running, Completed, Failed, Canceled, TimedOut, Skipped };
enum class State : uint8_t { Idle, Pending, Running, Stopping };
struct LifecycleRecord {
    Token token, parent;
    State state;
    Result result;
    uint32_t now, requested_at, started_at;
    bool started;
    ResourceMask acquired = 0; // cumulative ownership over this execution
    ResourceMask held = 0;     // ownership at this transition
};
// A continuation waits for success; a concurrent child belongs to a live parent.
enum class Dependency : uint8_t { AfterSuccess, Concurrent };
struct EventDependency {
    Token parent{};
    Dependency mode = Dependency::AfterSuccess;
    bool Concurrent() const { return mode == Dependency::Concurrent; }
};
enum class Resource : uint8_t { AudioOutput, AudioInput, LiveSession, Expression, Mouth, Subtitle, ServoYaw, ServoPitch, Lighting, Backlight, Camera, Storage };
constexpr ResourceMask Mask(Resource r) { return ResourceMask(1) << static_cast<unsigned>(r); }
inline constexpr size_t kResourceCount = static_cast<size_t>(Resource::Storage) + 1;
inline constexpr ResourceMask kAllResources = (ResourceMask(1) << kResourceCount) - 1;
constexpr bool ValidResources(ResourceMask mask) { return (mask & ~kAllResources) == 0; }
struct Descriptor {
    Type type;
    uint8_t priority;
    ResourceMask resources;
    uint32_t pending_ms; // zero means no deadline
    uint32_t running_ms;
    bool preemptible = false;
    bool may_preempt = false;
};
struct Context {
    uint32_t now;
    Token token;
};
using EventDescriptor = Descriptor;
using EventContext = Context;
using EventResult = Result;
class EventBase {
public:
    virtual ~EventBase() = default;
    virtual Descriptor Describe() const = 0;
    virtual bool CanStart(const Context&) const = 0;
    virtual Result OnStart(const Context&) = 0;
    virtual Result OnUpdate(const Context&) = 0;
    // Idempotent. Return false while an asynchronous stop is outstanding.
    // The manager retains every resource until this acknowledges cleanup.
    virtual bool OnStop(const Context&, Result) = 0;
};
} // namespace stackchan::events
