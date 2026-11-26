#pragma once

#include <cstdint>
#include <optional>
#include <string>

struct ProcessingConfig {
    struct Time {
        std::optional<double> start_seconds;
        std::optional<double> end_seconds;
    } time;

    struct Output {
        std::string csv_filename;
    } output;

    struct Fifo {
        std::size_t size;
        double sleep_seconds;
    } fifo;

    struct Led {
        double frequency_hz;
    } led;

    struct Roi {
        int centre_x;
        int centre_y;
        int radius;
    } roi;

    struct Pll {
        double frequency_hz;
        double phase;
        double alpha;
        double beta;
        std::size_t history_length;
        bool enabled;
    } pll;

    struct Decoder {
        double unit_seconds;
        std::size_t data_length;
        std::size_t packet_length;
    } decoder;

    struct Logging {
        bool print_decoded_packets;
        bool print_pixel_statistics;
        bool print_summary;
    } logging;
};

// Loads configuration from a YAML file.
// Throws yaml-cpp exception on error.
ProcessingConfig load_processing_config(const std::string& filename);