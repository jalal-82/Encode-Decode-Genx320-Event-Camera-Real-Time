#ifndef FIFO_HPP
#define FIFO_HPP

#include <cstdint>
#include <deque>
#include <utility>

// This header assumes that 'Event' is already defined by the includer
// (e.g. processing.hpp / event_queue.hpp) as Metavision::EventCD or similar.
// It only requires:
//   - event.t  (uint64_t or convertible)
//   - event.p  (bool or convertible to bool)

class fifo {
public:
    explicit fifo(std::uint64_t window_size_us = 100)
        : window_size_us_(window_size_us) {}

    template <typename EventType>
    std::pair<std::uint64_t, int> update(const EventType& event) {
        const int polarity = event.p ? 1 : 0;

        q_.emplace_back(event.t, polarity);
        running_sum_ += polarity;

        const std::uint64_t cutoff =
            event.t >= window_size_us_ ? event.t - window_size_us_ : 0;

        while (!q_.empty() && q_.front().first < cutoff) {
            running_sum_ -= q_.front().second;
            q_.pop_front();
        }

        return {event.t, running_sum_};
    }

    int get_sum() const noexcept {
        return running_sum_;
    }

    void clear() noexcept {
        q_.clear();
        running_sum_ = 0;
    }

private:
    std::uint64_t window_size_us_;
    std::deque<std::pair<std::uint64_t, int>> q_;
    int running_sum_ = 0;
};

#endif // FIFO_HPP