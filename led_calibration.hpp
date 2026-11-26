#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "processing.hpp"

namespace processing {

struct DetectedLED {
    double cx = 0.0;
    double cy = 0.0;
    std::uint64_t event_count = 0;
    std::size_t pixel_count = 0;
};

class LEDCalibration {
public:
    struct Settings {
        std::uint64_t event_limit = 20000;
        std::uint64_t min_events_per_pixel = 3;
        std::uint64_t min_events_per_cluster = 4000;
        double min_relative_cluster_activity = 0.05;
    };

    LEDCalibration() = default;

    explicit LEDCalibration(Settings settings)
        : settings_(settings) {}

    void reset() {
        events_seen_ = 0;
        done_ = false;
        pixel_counts_.clear();
        detected_leds_.clear();
    }

    // Consumes at most event_limit input events in total.
    // Runs detection and prints results once the limit is reached.
    void add_batch(const std::vector<Metavision::EventCD>& events) {
        if (done_) {
            return;
        }

        for (const auto& e : events) {
            if (events_seen_ >= settings_.event_limit) {
                break;
            }

            ++events_seen_;

            // Match the polarity used by the current runtime.
            if (e.p != 0) {
                ++pixel_counts_[{e.x, e.y}];
            }
        }

        if (events_seen_ >= settings_.event_limit) {
            find_leds();
            done_ = true;
            print_results();
        }
    }

    bool done() const {
        return done_;
    }

    std::uint64_t events_seen() const {
        return events_seen_;
    }

    const std::vector<DetectedLED>& leds() const {
        return detected_leds_;
    }

    const std::map<std::pair<int, int>, std::uint64_t>&
    pixel_counts() const {
        return pixel_counts_;
    }

private:
    using Pixel = std::pair<int, int>;

    void find_leds() {
        std::set<Pixel> unvisited;

        for (const auto& [pixel, count] : pixel_counts_) {
            if (count >= settings_.min_events_per_pixel) {
                unvisited.insert(pixel);
            }
        }

        std::vector<DetectedLED> clusters;

        while (!unvisited.empty()) {
            const Pixel seed = *unvisited.begin();
            unvisited.erase(unvisited.begin());

            std::vector<Pixel> pending{seed};

            std::uint64_t cluster_events = 0;
            std::size_t cluster_pixels = 0;
            double weighted_x = 0.0;
            double weighted_y = 0.0;

            while (!pending.empty()) {
                const Pixel current = pending.back();
                pending.pop_back();

                const std::uint64_t count =
                    pixel_counts_.at(current);

                cluster_events += count;
                ++cluster_pixels;

                weighted_x +=
                    static_cast<double>(current.first) * count;
                weighted_y +=
                    static_cast<double>(current.second) * count;

                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        if (dx == 0 && dy == 0) {
                            continue;
                        }

                        const Pixel neighbour{
                            current.first + dx,
                            current.second + dy
                        };

                        if (unvisited.erase(neighbour) == 1) {
                            pending.push_back(neighbour);
                        }
                    }
                }
            }

            if (cluster_events <
                settings_.min_events_per_cluster) {
                continue;
            }

            clusters.push_back(DetectedLED{
                weighted_x /
                    static_cast<double>(cluster_events),
                weighted_y /
                    static_cast<double>(cluster_events),
                cluster_events,
                cluster_pixels
            });
        }

        std::sort(
            clusters.begin(),
            clusters.end(),
            [](const DetectedLED& a, const DetectedLED& b) {
                return a.event_count > b.event_count;
            }
        );

        if (!clusters.empty()) {
            const std::uint64_t strongest_events =
                clusters.front().event_count;

            clusters.erase(
                std::remove_if(
                    clusters.begin(),
                    clusters.end(),
                    [this, strongest_events](
                        const DetectedLED& led
                    ) {
                        const double relative_activity =
                            static_cast<double>(led.event_count) /
                            static_cast<double>(strongest_events);

                        if (relative_activity >=
                            settings_
                                .min_relative_cluster_activity) {
                            return false;
                        }

                        std::cout
                            << "[calibration] rejected weak "
                            << "cluster at ("
                            << led.cx << ", " << led.cy << ")"
                            << " events=" << led.event_count
                            << " relative_activity="
                            << relative_activity
                            << '\n';

                        return true;
                    }
                ),
                clusters.end()
            );
        }

        detected_leds_ = std::move(clusters);
    }

    void print_results() const {
        if (detected_leds_.empty()) {
            std::cerr
                << "[calibration] no LED clusters found after "
                << events_seen_ << " events\n";
            return;
        }

        std::cout
            << "[calibration] examined " << events_seen_
            << " events; detected "
            << detected_leds_.size()
            << " LED cluster(s)\n";

        for (std::size_t i = 0;
             i < detected_leds_.size();
             ++i) {
            const auto& led = detected_leds_[i];

            std::cout
                << "[calibration] LED " << i
                << ": centre=("
                << led.cx << ", " << led.cy << ")"
                << ", active_pixels=" << led.pixel_count
                << ", events=" << led.event_count
                << '\n';
        }

        if (detected_leds_.size() > 3) {
            std::cerr
                << "[calibration] warning: expected at most "
                << "3 LEDs; found "
                << detected_leds_.size() << '\n';
        }
    }

    Settings settings_;
    std::uint64_t events_seen_ = 0;
    bool done_ = false;

    std::map<Pixel, std::uint64_t> pixel_counts_;
    std::vector<DetectedLED> detected_leds_;
};

} // namespace processing