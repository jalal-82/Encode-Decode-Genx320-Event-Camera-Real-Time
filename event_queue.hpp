#pragma once

#include <metavision/sdk/base/events/event_cd.h>

#include <vector>
#include <deque>
#include <mutex>
#include <condition_variable>
#include <cstddef>
#include <atomic>

// A bounded, thread-safe queue of event batches.
//
// Producer (camera/file callback):
//   - push()          : non-blocking, drops oldest batch when full.
//   - push_blocking() : blocks until there is room; never drops.
//
// Consumer (processing thread):
//   - pop(batch)      : blocks until a batch is available or the queue is stopped.
//
// The queue is used to decouple event ingestion from processing while
// preserving event order within each batch.

using Event = Metavision::EventCD;

class event_queue {
public:
    explicit event_queue(std::size_t max_batches)
        : _max_batches(max_batches) {}

    // Push a batch, dropping the oldest batch if the queue is full.
    // Non-blocking; used by the live-camera producer.
    void push(std::vector<Event> &&batch) {
        if (batch.empty()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(_mutex);
            if (_batches.size() >= _max_batches) {
                ++_dropped_batches;
                _batches.pop_front();
            }
            _batches.push_back(std::move(batch));
        }
        _condition_variable.notify_one();
    }

    // Push a batch, blocking until there is room or the queue is stopped.
    // Never drops a batch; used by the replay/file producer.
    void push_blocking(std::vector<Event> &&batch) {
        if (batch.empty()) {
            return;
        }
        {
            std::unique_lock<std::mutex> lock(_mutex);
            _condition_variable.wait(lock, [&] {
                return _batches.size() < _max_batches || _stopped;
            });
            if (_stopped) {
                return;
            }
            _batches.push_back(std::move(batch));
        }
        _condition_variable.notify_all();
    }

    // Pop a batch into `batch`. Blocks until a batch is available or the
    // queue is stopped. Returns false only when stopped and empty.
    bool pop(std::vector<Event> &batch) {
        std::unique_lock<std::mutex> lock(_mutex);
        _condition_variable.wait(lock, [&] {
            return !_batches.empty() || _stopped;
        });
        if (_batches.empty()) {
            return false;
        }
        batch = std::move(_batches.front());
        _batches.pop_front();
        // A slot just became free; wake any push_blocking() waiter.
        _condition_variable.notify_all();
        ++_pushed_batches;
        return true;
    }

    // Signal shutdown: wake all waiters and cause future pop() calls to
    // return false once the queue is drained.
    void stop() {
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _stopped = true;
        }
        _condition_variable.notify_all();
    }

    std::size_t dropped_batches() const {
        return _dropped_batches;
    }

    std::size_t pushed_batches() const {
        return _pushed_batches;
    }

private:
    std::size_t _max_batches;
    std::deque<std::vector<Event>> _batches;
    std::mutex _mutex;
    std::condition_variable _condition_variable;
    bool _stopped = false;
    std::size_t _dropped_batches = 0;
    std::size_t _pushed_batches = 0;
};