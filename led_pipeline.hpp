#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "event_queue.hpp"
#include "fifo.hpp"
#include "onset.hpp"
#include "pll.hpp"
#include "decode.hpp"


/**
 * Header-only processing pipeline for one LED.
 *
 * Pipeline:
 *
 *     event -> FIFO -> onset detector -> PLL -> decoder
 *
 * Each LED should have its own LEDPipeline instance.
 */
class LEDPipeline {
public:
    using Event = Metavision::EventCD;
    using DecodeResult = MFMHammingDecoder::DecodeResult;


    struct Config {
        // FIFO configuration
        std::size_t fifo_size = 1;
        double fifo_sleep_seconds = 0.0;

        // PLL configuration
        double pll_frequency_hz = 1.0;
        double pll_phase = 0.0;
        double pll_alpha = 0.0;
        double pll_beta = 0.0;
        std::size_t pll_history_length = 1;
        bool pll_enabled = true;

        // Decoder configuration
        double decoder_unit_seconds = 1.0;
        int decoder_data_length = 1;
        int decoder_packet_length = 1;
    };


    struct ProcessResult {
        // True when this event produced a new onset.
        bool onset_detected = false;

        // True when the PLL accepted/snapped the onset.
        bool was_snapped = false;

        // The onset time in seconds, if one was detected.
        std::optional<double> onset_time;

        // The PLL-snapped time in seconds, if available.
        std::optional<double> snapped_time;

        // A decoded packet, if one became available.
        std::optional<DecodeResult> decoded_packet;

        // FIFO output for the current event.
        std::uint64_t fifo_time_us = 0;
        int fifo_sum = 0;

        // Current PLL frequency.
        double pll_frequency = 0.0;
    };


    explicit LEDPipeline(const Config& pipeline_config)
        : config_(pipeline_config),
          fifo_(pipeline_config.fifo_size),
          pll_(
              pipeline_config.pll_frequency_hz,
              pipeline_config.pll_phase,
              pipeline_config.pll_alpha,
              pipeline_config.pll_beta,
              std::nullopt,
              pipeline_config.pll_history_length,
              pipeline_config.pll_enabled
          ),
          decoder_(
              pipeline_config.decoder_unit_seconds,
              pipeline_config.decoder_data_length,
              pipeline_config.decoder_packet_length
          ) {
        reset();
    }


    /**
     * Reset all state belonging to this LED.
     */
    void reset() {
        fifo_.clear();
        onset_detector_.clear();
        pll_.clear();
        decoder_.reset();

        skip_fifo_until_s_ = -1.0;
        previous_onset_.reset();

        total_events_ = 0;
        roi_events_ = 0;
    }


    /**
     * Process one event belonging to this LED.
     *
     * The caller is responsible for filtering events spatially and only
     * passing events that belong to this LED.
     */
    ProcessResult process_event(const Event& event) {
        ProcessResult result;

        ++total_events_;
        ++roi_events_;

        const double event_time_s =
            static_cast<double>(event.t) * 1e-6;

        result.pll_frequency = pll_.getFrequency();

        /*
         * Ignore events during the post-onset sleep period.

         * We still update the onset detector with zero so that the
         * detector remains quiet during this period.
         */
        if (event_time_s < skip_fifo_until_s_) {
            onset_detector_.update(event_time_s, 0.0);
            return result;
        }

        const auto [fifo_time_us, fifo_sum] = fifo_.update(event);

        result.fifo_time_us = fifo_time_us;
        result.fifo_sum = fifo_sum;

        const auto onset_time =
            onset_detector_.update(
                event_time_s,
                static_cast<double>(fifo_sum)
            );

        if (!onset_time.has_value()) {
            return result;
        }

        result.onset_detected = true;
        result.onset_time = onset_time;

        /*
         * Once an onset has been found:
         *
         * 1. Ignore events for the configured sleep period.
         * 2. Clear the onset detector.
         * 3. Clear the FIFO.
         * 4. Feed the onset into the PLL.
         */
        skip_fifo_until_s_ =
            onset_time.value() + config_.fifo_sleep_seconds;

        onset_detector_.clear();
        previous_onset_ = onset_time;
        fifo_.clear();

        const PLLUpdateResult pll_result =
            pll_.update(onset_time.value());

        result.was_snapped = pll_result.was_snapped;
        result.snapped_time = pll_result.snapped_time;

        const double decoder_time =
            pll_result.snapped_time.value_or(onset_time.value());

        result.decoded_packet =
            decoder_.process_onset(decoder_time);

        result.pll_frequency = pll_.getFrequency();

        return result;
    }


    /**
     * Process an event only if it has already been spatially filtered.
     *
     * This is an alias for process_event(), included to make the call site
     * easier to understand.
     */
    ProcessResult process_roi_event(const Event& event) {
        return process_event(event);
    }


    /*
     * Accessors.
     */

    const fifo& get_fifo() const {
        return fifo_;
    }

    const RealTimeOnset& get_onset_detector() const {
        return onset_detector_;
    }

    const RealTimePLL& get_pll() const {
        return pll_;
    }

    const MFMHammingDecoder& get_decoder() const {
        return decoder_;
    }

    RealTimePLL& get_pll() {
        return pll_;
    }

    MFMHammingDecoder& get_decoder() {
        return decoder_;
    }

    std::optional<double> previous_onset() const {
        return previous_onset_;
    }

    double skip_fifo_until() const {
        return skip_fifo_until_s_;
    }

    std::uint64_t total_events() const {
        return total_events_;
    }

    std::uint64_t roi_events() const {
        return roi_events_;
    }

    std::size_t recovered_clock_ticks() const {
        return pll_.getClock().size();
    }


private:
    Config config_;

    fifo fifo_;
    RealTimeOnset onset_detector_;
    RealTimePLL pll_;
    MFMHammingDecoder decoder_;

    double skip_fifo_until_s_ = -1.0;
    std::optional<double> previous_onset_;

    std::uint64_t total_events_ = 0;
    std::uint64_t roi_events_ = 0;
};