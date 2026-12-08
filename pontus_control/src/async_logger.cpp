#include "pontus_control/async_logger.hpp"

#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>

namespace pontus_control {

async_logger::async_logger(const std::string & log_dir) {
  std::filesystem::create_directories(log_dir);
  file_path_ = log_dir + "/pontus_" + current_timestamp(true) + ".log";
  file_stream_.open(file_path_, std::ios::out | std::ios::app);
  worker_thread_ = std::thread(&async_logger::worker_loop, this);
}

async_logger::~async_logger() {
  running_.store(false);
  cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  if (file_stream_.is_open()) {
    file_stream_.flush();
    file_stream_.close();
  }
}

void async_logger::log(const std::string & level, const std::string & message) {
  std::ostringstream oss;
  oss << "[" << current_timestamp(false) << "] [" << level << "] " << message;
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.push(oss.str());
  }
  cv_.notify_one();
}

void async_logger::worker_loop() {
  while (true) {
    std::unique_lock<std::mutex> lock(queue_mtx_);
    cv_.wait(lock, [this]() { return !queue_.empty() || !running_.load(); });

    while (!queue_.empty()) {
      std::string entry = std::move(queue_.front());
      queue_.pop();
      lock.unlock();

      if (file_stream_.is_open()) {
        file_stream_ << entry << '\n';
        file_stream_.flush();
      }

      lock.lock();
    }

    if (!running_.load()) {
      break;
    }
  }
}

std::string async_logger::current_timestamp(bool for_filename) {
  auto now = std::chrono::system_clock::now();
  std::time_t now_c = std::chrono::system_clock::to_time_t(now);
  std::tm local_tm{};
  localtime_r(&now_c, &local_tm);

  std::ostringstream oss;
  if (for_filename) {
    oss << std::put_time(&local_tm, "%Y%m%d_%H%M%S");
  } else {
    oss << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S");
  }
  return oss.str();
}

}  // namespace pontus_control