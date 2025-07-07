#pragma once

#include <chrono>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

class CsvDataLogger
{
  public:
    inline static CsvDataLogger &getInstance()
    {
        static CsvDataLogger instance;
        return instance;
    }

    inline void open(const std::string &base_filename, const std::vector<std::string> &headers)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_)
        {
            std::string filename_with_timestamp = base_filename + "_" + getCurrentTimestamp() + ".csv";
            file_.open(filename_with_timestamp);
            for (size_t i = 0; i < headers.size(); ++i)
            {
                file_ << headers[i];
                if (i != headers.size() - 1)
                    file_ << ",";
            }
            file_ << "\n";
            initialized_ = true;
        }
    }

    inline void addDataPoint(const std::vector<double> &values)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_)
            return;
        for (size_t i = 0; i < values.size(); ++i)
        {
            file_ << values[i];
            if (i != values.size() - 1)
                file_ << ",";
        }
        file_ << "\n";
    }

    inline void close()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (file_.is_open())
            file_.close();
        initialized_ = false;
    }

  private:
    CsvDataLogger() : initialized_(false) {}
    inline ~CsvDataLogger() { close(); }

    std::ofstream file_;
    std::mutex mutex_;
    bool initialized_;

    inline std::string getCurrentTimestamp()
    {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);

        std::stringstream ss;
        std::tm buf;
        localtime_r(&in_time_t, &buf);
        ss << std::put_time(&buf, "%Y_%m_%d_%H_%M_%S");
        return ss.str();
    }
};
