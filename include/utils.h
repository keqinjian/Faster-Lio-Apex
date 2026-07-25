//
// Created by xiang on 2021/10/11.
//

#ifndef FASTER_LIO_UTILS_H
#define FASTER_LIO_UTILS_H

#include <glog/logging.h>
#include <chrono>
#include <fstream>
#include <map>
#include <numeric>
#include <string>

namespace faster_lio {

/// timer
class Timer {
   public:
    struct TimerRecord {
        TimerRecord() = default;
        TimerRecord(const std::string& name, double time_usage) {
            func_name_ = name;
            time_usage_in_ms_.reserve(kMaxRetainedSamples);
            Add(time_usage);
        }
        void Add(double time_usage) {
            total_time_in_ms_ += time_usage;
            ++total_calls_;
            // 在线运行只保留有限原始样本，长期飞行不会因调试计时 vector 持续扩容。
            if (time_usage_in_ms_.size() < kMaxRetainedSamples) {
                time_usage_in_ms_.emplace_back(time_usage);
            }
        }
        static constexpr std::size_t kMaxRetainedSamples = 4096;
        std::string func_name_;
        std::vector<double> time_usage_in_ms_;
        double total_time_in_ms_ = 0.0;
        std::size_t total_calls_ = 0;
    };

    /**
     * call F and save its time usage
     * @tparam F
     * @param func
     * @param func_name
     */
    template <class F>
    static void Evaluate(F&& func, const std::string& func_name) {
        auto t1 = std::chrono::steady_clock::now();
        std::forward<F>(func)();
        auto t2 = std::chrono::steady_clock::now();
        auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;

        if (records_.find(func_name) != records_.end()) {
            records_[func_name].Add(time_used);
        } else {
            records_.insert({func_name, TimerRecord(func_name, time_used)});
        }
    }

    /// print the run time
    static void PrintAll() {
        LOG(INFO) << ">>> ===== Printing run time =====";
        for (const auto& r : records_) {
            LOG(INFO) << "> [ " << r.first << " ] average time usage: "
                      << r.second.total_time_in_ms_ / double(r.second.total_calls_)
                      << " ms , called times: " << r.second.total_calls_
                      << ", retained samples: " << r.second.time_usage_in_ms_.size();
        }
        LOG(INFO) << ">>> ===== Printing run time end =====";
    }

    /// dump to a log file
    static void DumpIntoFile(const std::string& file_name) {
        std::ofstream ofs(file_name, std::ios::out);
        if (!ofs.is_open()) {
            LOG(ERROR) << "Failed to open file: " << file_name;
            return;
        } else {
            LOG(INFO) << "Dump Time Records into file: " << file_name;
        }

        size_t max_length = 0;
        for (const auto& iter : records_) {
            ofs << iter.first << ", ";
            if (iter.second.time_usage_in_ms_.size() > max_length) {
                max_length = iter.second.time_usage_in_ms_.size();
            }
        }
        ofs << std::endl;

        for (size_t i = 0; i < max_length; ++i) {
            for (const auto& iter : records_) {
                if (i < iter.second.time_usage_in_ms_.size()) {
                    ofs << iter.second.time_usage_in_ms_[i] << ",";
                } else {
                    ofs << ",";
                }
            }
            ofs << std::endl;
        }
        ofs.close();
    }

    /// get the average time usage of a function
    static double GetMeanTime(const std::string& func_name) {
        if (records_.find(func_name) == records_.end()) {
            return 0.0;
        }

        const auto& r = records_[func_name];
        return r.total_time_in_ms_ / double(r.total_calls_);
    }

    /// clean the records
    static void Clear() { records_.clear(); }

   private:
    static std::map<std::string, TimerRecord> records_;
};

}  // namespace faster_lio

#endif  // FASTER_LIO_UTILS_H
