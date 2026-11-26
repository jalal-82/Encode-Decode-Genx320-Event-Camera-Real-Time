#ifndef ONSET_HPP
#define ONSET_HPP

#include <cstddef>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

class RealTimeOnset {
    public:
        RealTimeOnset(
            double gradient_threshold = 200000.0,
            double amplitude_threshold = 0.5,
            int safegap = 3,
            bool store_history = false
        )
            : gradient_threshold_(gradient_threshold),
              amplitude_threshold_(amplitude_threshold),
              safegap_(safegap < 0 ? 0 : safegap),
              store_history_(store_history),
              armed_(true) {}
    
        std::optional<double> update(double t, double v) {
            gradient_ = 0.0;
            append_sample(t, v);
    
            if (v <= 0.0) {
                armed_ = true;
                buffer_.clear();
                return std::nullopt;
            }
    
            if (!armed_ || buffer_.size() < buffer_size()) {
                return std::nullopt;
            }
    
            const auto [t_start, v_start] = buffer_.front();
            const auto [t_end, v_end] = buffer_.back();
    
            if (v_start < amplitude_threshold_) {
                return std::nullopt;
            }
    
            const double dt = t_end - t_start;
            if (dt <= 0.0) {
                return std::nullopt;
            }
    
            gradient_ = (v_end - v_start) / dt;
            if (gradient_ < gradient_threshold_) {
                return std::nullopt;
            }
    
            armed_ = false;
    
            if (store_history_) {
                onset_times_.push_back(t_start);
            }
    
            return t_start;
        }
    
        void clear() {
            buffer_.clear();
            onset_times_.clear();
            armed_ = true;
            gradient_ = 0.0;
        }
    
        bool is_armed() const noexcept {
            return armed_;
        }
    
        const std::vector<double>& getOnsets() const noexcept {
            return onset_times_;
        }
    
        double getGradient() const noexcept {
            return gradient_;
        }
    
    private:
        std::size_t buffer_size() const noexcept {
            return static_cast<std::size_t>(safegap_) + 1;
        }
    
        void append_sample(double t, double v) {
            buffer_.emplace_back(t, v);
    
            while (buffer_.size() > buffer_size()) {
                buffer_.pop_front();
            }
        }
    
        double gradient_threshold_;
        double amplitude_threshold_;
        int safegap_;
        bool store_history_;
    
        bool armed_;
        double gradient_ = 0.0;
        std::deque<std::pair<double, double>> buffer_;
        std::vector<double> onset_times_;
    };

#endif