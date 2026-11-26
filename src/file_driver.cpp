#include <metavision/sdk/stream/camera.h>
#include <metavision/sdk/base/events/event_cd.h>

#include "event_queue.hpp"
#include "processing.hpp"

#include <atomic>
#include <csignal>
#include <iostream>
#include <thread>
#include <vector>
#include <future>
#include <chrono>
#include <filesystem>
#include <chrono>


using Event = Metavision::EventCD;
using EventBatch = std::vector<Event>;

std::atomic<bool> running{true};

void handle_sigint(int) {
    running.store(false);
}

int main(int argc, char *argv[]) {
    // Usage:
    //   ./aemot_replay <config_name> [path_to_raw_or_hdf5]
    // If no path is given, tries to open the first available camera.
    if (argc < 2) {
        std::cerr << "usage: " << argv[0]
                  << " <config_name> [path_to_event_file]\n";
        return 1;
    }

    const std::string config_name = argv[1];
    const std::string file_path = (argc >= 3) ? argv[2] : "";

    std::signal(SIGINT, handle_sigint);

    event_queue queue(256);


    // Worker thread: run processing setup, then consume batches.
    std::promise<bool> setup_promise;
    std::thread worker([&]() {
        const bool ok = processing::setup("config.yaml");
        setup_promise.set_value(ok);

        if (!ok) {
            std::cerr << "[driver] processing setup failed\n";
            running.store(false);
            return;
        }

        EventBatch batch;
        while (queue.pop(batch)) {
            processing::process_batch(batch);
        }

        processing::teardown();
    });

    if (!setup_promise.get_future().get()) {
        queue.stop();
        worker.join();
        return 1;
    }

    // --- Prophesee-style camera/file initialisation ---

    Metavision::Camera cam;

    Metavision::FileConfigHints hints;

    if (!file_path.empty()) {
        // Open event file (.raw, .hdf5, etc.)
        try {
            hints.real_time_playback(true);
            cam = Metavision::Camera::from_file(file_path, hints);
            
        } catch (const std::exception &e) {
            std::cerr << "[driver] failed to open file '" << file_path
                      << "': " << e.what() << "\n";
            running.store(false);
            queue.stop();
            worker.join();
            return 1;
        }
    } else {
        // Open first available event-based camera
        try {
            cam = Metavision::Camera::from_first_available();
        } catch (const std::exception &e) {
            std::cerr << "[driver] no camera found and no file specified: "
                      << e.what() << "\n";
            running.store(false);
            queue.stop();
            worker.join();
            return 1;
        }
    }

    // --- Event callback: batch and push into queue ---

    constexpr std::size_t batch_size = 4096;
    EventBatch batch;
    batch.reserve(batch_size);

    cam.cd().add_callback([&](const Event *begin, const Event *end) {
        if (!running.load()) {
            return;
        }

        for (const Event *it = begin; it != end; ++it) {
            batch.push_back(*it);

            if (batch.size() >= batch_size) {
                queue.push_blocking(std::move(batch));
                batch.clear();
                batch.reserve(batch_size);
            }
        }
    });

    cam.start();

    // Run until:
    //  - file ends (cam.is_running() becomes false), or
    //  - user presses Ctrl+C (running becomes false).
    while (running.load() && cam.is_running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    cam.stop();

    // Flush any trailing partial batch
    if (!batch.empty() && running.load()) {
        queue.push_blocking(std::move(batch));
    }

    queue.stop();
    worker.join();

    return 0;
}
