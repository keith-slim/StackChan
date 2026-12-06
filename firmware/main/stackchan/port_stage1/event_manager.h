#pragma once
#include <tuple>
#include <type_traits>
#include <utility>

namespace stackchan::stage1 {
// Registered events own their state and expose Tick(context, available).
// A blocked tick still advances/discards deadlines according to each event's
// existing policy. Registry order is priority, not an event-name switch.
template<class Context, class... Events>
class EventManager {
public:
    bool Tick(const Context& context, bool available) {
        bool accepted = false;
        std::apply([&](auto&... event) {
            ((accepted = event.Tick(context, available && !accepted) || accepted), ...);
        }, events_);
        return accepted;
    }
    template<class Event> Event& Get() { return std::get<Event>(events_); }
    template<class Event> const Event& Get() const { return std::get<Event>(events_); }
    void Reset() { std::apply([](auto&... event) { (event.Reset(), ...); }, events_); }
private:
    std::tuple<Events...> events_;
};
} // namespace stackchan::stage1
