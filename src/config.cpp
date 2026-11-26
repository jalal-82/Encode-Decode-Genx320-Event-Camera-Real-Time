#include "config.hpp"

#include <cstdio>
#include <yaml-cpp/yaml.h>
#include <iostream>

ProcessingConfig load_processing_config(const std::string& filename) {
    const YAML::Node yaml = YAML::LoadFile(filename);

    ProcessingConfig config;

    // time
    if (yaml["time"]["start_seconds"].IsNull()) {
        config.time.start_seconds = std::nullopt;
    } else {
        config.time.start_seconds =
            yaml["time"]["start_seconds"].as<double>();
    }

    if (yaml["time"]["end_seconds"].IsNull()) {
        config.time.end_seconds = std::nullopt;
    } else {
        config.time.end_seconds =
            yaml["time"]["end_seconds"].as<double>();
    }

    // output
    config.output.csv_filename =
        yaml["output"]["csv_filename"].as<std::string>();

    // fifo
    // config.fifo.size =
    //     yaml["fifo"]["size"].as<std::size_t>();

    config.fifo.size = 
        (1/(yaml["led"]["frequency_hz"].as<double>())) * 1e+6; // in Microseconds
    // config.fifo.sleep_seconds =
    //     yaml["fifo"]["sleep_seconds"].as<double>();

    config.fifo.sleep_seconds = 
        2 * (1/yaml["led"]["frequency_hz"].as<double>()) * yaml["fifo"]["sleep_percentage"].as<double>();

    std::cout << " [CONFIG] Sleep Time: "
              <<  config.fifo.sleep_seconds * 1e+6
              << " Microseconds"
              << '\n';

    // led
    config.led.frequency_hz =
        yaml["led"]["frequency_hz"].as<double>();

    // roi
    config.roi.centre_x =
        yaml["roi"]["centre_x"].as<int>();

    config.roi.centre_y =
        yaml["roi"]["centre_y"].as<int>();

    config.roi.radius =
        yaml["roi"]["radius"].as<int>();

    // pll
    config.pll.frequency_hz =
        yaml["led"]["frequency_hz"].as<double>();

    config.pll.phase =
        yaml["pll"]["phase"].as<double>();

    config.pll.alpha =
        yaml["pll"]["alpha"].as<double>();

    config.pll.beta =
        yaml["pll"]["beta"].as<double>();

    config.pll.history_length =
        yaml["pll"]["history_length"].as<std::size_t>();

    config.pll.enabled =
        yaml["pll"]["enabled"].as<bool>();

    // decoder
    // config.decoder.unit_seconds =
    //     yaml["decoder"]["unit_seconds"].as<double>();

    config.decoder.unit_seconds = 
        2 * (1/yaml["led"]["frequency_hz"].as<double>());

    // std::cout << "decoder Window (in microseconds)"
    //     <<  config.decoder.unit_seconds * 1e+6;

    config.decoder.data_length =
        yaml["decoder"]["data_length"].as<std::size_t>();

    config.decoder.packet_length =
        yaml["decoder"]["packet_length"].as<std::size_t>();

    // logging
    config.logging.print_decoded_packets =
        yaml["logging"]["print_decoded_packets"].as<bool>();

    config.logging.print_pixel_statistics =
        yaml["logging"]["print_pixel_statistics"].as<bool>();

    config.logging.print_summary =
        yaml["logging"]["print_summary"].as<bool>();

    return config;
}