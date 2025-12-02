// Copyright (c) 2024，D-Robotics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <sys/stat.h>
#include <sstream>
#include <filesystem>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "opencv2/opencv.hpp"
#ifdef CV_BRIDGE_CPP
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>

namespace fs = std::filesystem;

class ImgReceiverNode : public rclcpp::Node {
public:
  ImgReceiverNode() : Node("img_receiver_node") {
    this->declare_parameter("sub_topic", "/image_combine_raw");
    this->get_parameter("sub_topic", sub_topic_);
    this->declare_parameter("dir", "./data");
    this->get_parameter("dir", dir_);

    sub_ = this->create_subscription<sensor_msgs::msg::Image>(sub_topic_, 10, std::bind(&ImgReceiverNode::image_callback, this, std::placeholders::_1));

    // 启动多个保存线程
    int num_threads = 5;
    for (int i = 0; i < num_threads; i++) {
      workers_.emplace_back(&ImgReceiverNode::save_worker, this, i);
    }

    // 启动统计线程
    stats_thread_ = std::thread(&ImgReceiverNode::stats_worker, this);

    RCLCPP_WARN(this->get_logger(), "Started! sub_topic: %s, save dir: %s, workers: %d", sub_topic_.c_str(), dir_.c_str(), num_threads);

    if (!fs::exists(dir_)) {
      fs::create_directory(dir_);
    }
  }

  ~ImgReceiverNode() {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      stop_ = true;
    }
    cv_.notify_all();

    for (auto &t : workers_) {
      if (t.joinable()) t.join();
    }

    stats_stop_ = true;
    if (stats_thread_.joinable()) stats_thread_.join();
  }

private:
  struct ImageItem {
    cv::Mat img;
    std::string filename;
  };

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (msg->encoding != "nv12") {
      RCLCPP_ERROR(this->get_logger(), "Unrecognized encoding [%s]", msg->encoding.c_str());
      return;
    }

    int width = msg->width;
    int height = msg->height;

    cv::Mat nv12(height + height / 2, width, CV_8UC1, const_cast<unsigned char *>(msg->data.data()));
    cv::Mat bgr;
    cv::cvtColor(nv12, bgr, cv::COLOR_YUV2BGR_NV12);

    std::stringstream ss;
    ss << dir_ << "/combine_" << std::setw(9) << std::setfill('0') << msg->header.stamp.sec // 秒补齐9位
       << "_" << std::setw(9) << std::setfill('0') << msg->header.stamp.nanosec             // 纳秒补齐9位
       << ".jpg";

    {
      std::lock_guard<std::mutex> lock(mtx_);
      queue_.push({bgr.clone(), ss.str()});
    }
    cv_.notify_one();
  }

  void save_worker(int id) {
    while (true) {
      ImageItem item;
      {
        std::unique_lock<std::mutex> lock(mtx_);
        cv_.wait(lock, [this]() { return !queue_.empty() || stop_; });
        if (stop_ && queue_.empty()) break;
        item = std::move(queue_.front());
        queue_.pop();
      }
      cv::imwrite(item.filename, item.img);
      total_saved_++;
    }
  }

  void stats_worker() {
    size_t last_count = 0;
    auto last_time = std::chrono::steady_clock::now();

    while (!stats_stop_) {
      std::this_thread::sleep_for(std::chrono::seconds(5)); // ⬅ 改成 5 秒
      auto now = std::chrono::steady_clock::now();
      size_t count = total_saved_.load();
      double fps = (count - last_count) / std::chrono::duration<double>(now - last_time).count();
      RCLCPP_INFO(this->get_logger(), "Total save FPS (last 5s): %.2f", fps);
      last_count = count;
      last_time = now;
    }
  }

  // ROS
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  std::string dir_;
  std::string sub_topic_;

  // 队列 & 多线程
  std::queue<ImageItem> queue_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::vector<std::thread> workers_;
  bool stop_ = false;

  // FPS 统计
  std::atomic<size_t> total_saved_{0};
  std::thread stats_thread_;
  std::atomic<bool> stats_stop_{false};
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImgReceiverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}