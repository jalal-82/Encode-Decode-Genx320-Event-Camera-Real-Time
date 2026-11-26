#include "processing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <utility>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "config.hpp"
#include "event_queue.hpp"
#include "fifo.hpp"
#include "onset.hpp"
#include "pll.hpp"
#include "decode.hpp"
#include "led_calibration.hpp"

namespace processing {
namespace {

using Event = Metavision::EventCD;

std::uint64_t total_events = 0;
std::uint64_t roi_events = 0;

std::int64_t t_start_us = -1;
bool first_event_seen = false;

std::ofstream csv_file;
bool csv_open = false;

fifo roi_fifo(1);
double skip_fifo_until_s = -1.0;

RealTimeOnset onset_detector;
std::optional<double> prev_onset;

RealTimePLL digital_pll(1.0, 0.0, 0.0, 0.0, std::nullopt, 1, true);
MFMHammingDecoder decoder(1.0, 1, 1);

std::string g_poem;  // global accumulator

ProcessingConfig config;

// Single LED runtime state (temporary until multi-LED routing is added)
int calibrated_cx = 0;
int calibrated_cy = 0;

LEDCalibration led_calibration;

const auto start = std::chrono::steady_clock::now();
std::int64_t first_event_t_us = -1;
std::int64_t last_event_t_us = -1;

const char* status_string(MFMHammingDecoder::Status status) {
    switch (status) {
    case MFMHammingDecoder::Status::OK:
        return "ok";
    case MFMHammingDecoder::Status::CORRECTED:
        return "corrected";
    case MFMHammingDecoder::Status::UNCORRECTABLE:
        return "uncorrectable";
    }
    return "unknown";
}

void print_decoded_packet(
    const MFMHammingDecoder::DecodeResult& result
) {
    const auto& bytes = result.bytes;

    std::cout << "[DECODE] bytes=["
              << static_cast<int>(bytes[0]) << ", "
              << static_cast<int>(bytes[1]) << ", "
              << static_cast<int>(bytes[2]) << "]"
              << " status=" << status_string(result.status)
              << '\n';
}

void print_decoded_packet_ascii(
    const MFMHammingDecoder::DecodeResult& result
) {
    const auto& bytes = result.bytes;

    for (std::uint8_t byte : bytes) {
        const char c = static_cast<char>(byte);

        g_poem.push_back(c);

        // Print the current sentence-in-progress on its own line
        std::cout << g_poem << '\r' << std::flush;

        // Sentence complete: finish the line and reset for the next sentence
        if (c == '?') {
            std::cout << '\n';
            g_poem.clear();
        }
    }
}
void write_csv(
    std::uint64_t t_us,
    int sum,
    double pll_frequency,
    const std::optional<double>& onset_time = std::nullopt,
    const std::optional<double>& snapped_time = std::nullopt,
    bool was_snapped = false
) {
    if (!csv_open || !csv_file.is_open()) {
        return;
    }

    csv_file << t_us << ','
             << sum << ','
             << pll_frequency << ',';

    if (onset_time.has_value()) {
        csv_file << onset_time.value();
    }
    csv_file << ',';

    if (snapped_time.has_value()) {
        csv_file << snapped_time.value();
    }
    csv_file << ',';

    csv_file << (was_snapped ? 1 : 0) << '\n';
}

} // namespace

bool setup(const std::string& config_name) {
    try {
        config = load_processing_config(config_name);
    } catch (const YAML::Exception& error) {
        std::cerr << "Failed to load configuration file '"
                  << config_name << "': "
                  << error.what()
                  << '\n';
        return false;
    }

    total_events = 0;
    roi_events = 0;

    roi_fifo.clear();
    onset_detector.clear();
    digital_pll.clear();
    decoder.reset();

    g_poem.clear();

    first_event_seen = false;
    t_start_us = -1;
    skip_fifo_until_s = -1.0;
    prev_onset = std::nullopt;

    calibrated_cx = 0;
    calibrated_cy = 0;

    led_calibration.reset();

    roi_fifo = fifo(config.fifo.size);

    

    digital_pll = RealTimePLL(
        config.pll.frequency_hz,
        config.pll.phase,
        config.pll.alpha,
        config.pll.beta,
        std::nullopt,
        config.pll.history_length,
        config.pll.enabled
    );

    decoder = MFMHammingDecoder(
        config.decoder.unit_seconds,
        config.decoder.data_length,
        config.decoder.packet_length
    );

    csv_file.open(
        config.output.csv_filename,
        std::ios::out | std::ios::trunc
    );

    if (!csv_file.is_open()) {
        std::cerr << "Failed to open CSV file '"
                  << config.output.csv_filename
                  << "' for writing\n";
        csv_open = false;
        return false;
    }

    csv_file << "t_us,sum,pll_frequency,onset_time,snapped_time,was_snapped\n";
    csv_open = true;

    const auto start = std::chrono::steady_clock::now();
    first_event_t_us = -1;
    last_event_t_us = -1;

    return true;
}

void process_batch(const std::vector<Event>& events) {
    total_events += events.size();

    for (const auto& e : events) {
        const std::int64_t event_t_us = static_cast<std::int64_t>(e.t);

        if (first_event_t_us < 0) {
            first_event_t_us = event_t_us;
        }

        // Event timestamps are expected to be non-decreasing,
        // but this also handles unordered batches safely.
        if (event_t_us > last_event_t_us) {
            last_event_t_us = event_t_us;
        }
    }

    // Calibration phase: collect events, detect LEDs, then skip this batch.
    if (!led_calibration.done()) {
        led_calibration.add_batch(events);
        return;
    }

    // For now, only single-LED runtime is implemented.
    const auto& leds = led_calibration.leds();
    if (leds.size() != 1) {
        // Multi-LED routing to be implemented later.
        return;
    }

    calibrated_cx = static_cast<int>(std::lround(leds[0].cx));
    calibrated_cy = static_cast<int>(std::lround(leds[0].cy));

    const int cx = calibrated_cx;
    const int cy = calibrated_cy;
    const int r  = config.roi.radius;

    for (const auto& e : events) {
        if (!first_event_seen) {
            t_start_us = static_cast<std::int64_t>(e.t);
            first_event_seen = true;
        }

        const double relative_t_s =
            static_cast<double>(static_cast<std::int64_t>(e.t) - t_start_us)
            * 1e-6;

        if (config.time.start_seconds.has_value() &&
            relative_t_s < config.time.start_seconds.value()) {
            continue;
        }

        if (config.time.end_seconds.has_value() &&
            relative_t_s > config.time.end_seconds.value()) {
            return;
        }

        const int dx = std::abs(static_cast<int>(e.x) - cx);
        const int dy = std::abs(static_cast<int>(e.y) - cy);

 
        if (dx > r || dy > r) {
            continue;
        }

        if (e.p == 0) {
            continue;
        }

        ++roi_events;

        const double t_sec = static_cast<double>(e.t) * 1e-6;

        if (t_sec < skip_fifo_until_s) {
            onset_detector.update(t_sec, 0.0);
            write_csv(
                static_cast<std::uint64_t>(e.t),
                0,
                digital_pll.getFrequency()
            );
            continue;
        }

        const auto [t_us, sum] = roi_fifo.update(e);

        const auto onset_time =
            onset_detector.update(t_sec, static_cast<double>(sum));

        if (!onset_time.has_value()) {
            write_csv(
                t_us,
                sum,
                digital_pll.getFrequency(),
                onset_time.value_or(t_sec)
            );
            continue;
        }

        skip_fifo_until_s = onset_time.value() + config.fifo.sleep_seconds;
        onset_detector.clear();
        prev_onset = onset_time;
        roi_fifo.clear();

        const PLLUpdateResult pll_result =
            digital_pll.update(onset_time.value());

        const double decoder_time =
            pll_result.snapped_time.value_or(onset_time.value());

        const auto decode_result = decoder.process_onset(decoder_time);

        if (decode_result.has_value() && config.logging.print_decoded_packets) {
            print_decoded_packet_ascii(decode_result.value());
        }

        write_csv(
            t_us,
            sum,
            digital_pll.getFrequency(),
            onset_time,
            pll_result.snapped_time,
            pll_result.was_snapped
        );
    }
}

void teardown() {
    if (csv_open && csv_file.is_open()) {
        csv_file.close();
    }
    csv_open = false;

    const auto end = std::chrono::steady_clock::now();
    const std::chrono::duration<double> elapsed_seconds = end - start;

    // std::cout << "\n=== DECODED POEM ===\n"
    //           << g_poem
    //           << "\n====================\n";

    // if (config.logging.print_pixel_statistics) {
    //     const auto& pixel_counts = led_calibration.pixel_counts();

    //     std::vector<std::pair<std::pair<int, int>, std::uint64_t>> sorted_pixels(
    //         pixel_counts.begin(),
    //         pixel_counts.end()
    //     );
    //     std::sort(
    //         sorted_pixels.begin(),
    //         sorted_pixels.end(),
    //         [](const auto& a, const auto& b) {
    //             return a.second > b.second;
    //         }
    //     );

    //     std::cout << "[pixel_stats] final total events = "
    //               << total_events << "\n";
    //     for (std::size_t i = 0;
    //          i < std::min<std::size_t>(2, sorted_pixels.size());
    //          ++i) {
    //         const auto& [xy, count] = sorted_pixels[i];
    //         std::cout << " final_top_pixel[" << i << "] = ("
    //                   << xy.first << ", " << xy.second
    //                   << ") count = " << count << "\n";
    //     }
    // }

    if (config.logging.print_summary) {
        std::cout << "[processing] total events processed: "
                  << total_events << '\n';
        std::cout << "[processing] ROI events: "
                  << roi_events << '\n';

        if (first_event_t_us >= 0 && last_event_t_us >= 0) {
            const std::int64_t duration_us =
            last_event_t_us - first_event_t_us;

            const double duration_s =
                static_cast<double>(duration_us) * 1e-6;

            std::cout << "[processing] first event time: "
                    << first_event_t_us << " us\n";
            std::cout << "[processing] last event time: "
                    << last_event_t_us << " us\n";
            std::cout << "[processing] dataset duration: "
                    << duration_us << " us ("
                    << duration_s << " s)\n";
            std::cout << "Elapsed: " << elapsed_seconds.count() << " seconds\n";
        } else {
            std::cout << "[processing] dataset duration: no events received\n";
        }
    }
}

} // namespace processing