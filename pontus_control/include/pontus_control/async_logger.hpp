#ifndef PONTUS_CONTROL__ASYNC_LOGGER_HPP_
#define PONTUS_CONTROL__ASYNC_LOGGER_HPP_

#include <atomic>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

namespace pontus_control {

class async_logger {
public:
  explicit async_logger(const std::string & log_dir = "logs");
  ~async_logger();

  async_logger(const async_logger &) = delete;
  async_logger & operator=(const async_logger &) = delete;

  void log(const std::string & level, const std::string & message);
  std::string file_path() const { return file_path_; }

private:
  void worker_loop();
  static std::string current_timestamp(bool for_filename);

  std::string file_path_;
  std::ofstream file_stream_;
  std::mutex queue_mtx_;
  std::condition_variable cv_;
  std::queue<std::string> queue_;
  std::atomic<bool> running_{true};
  std::thread worker_thread_;
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__ASYNC_LOGGER_HPP_