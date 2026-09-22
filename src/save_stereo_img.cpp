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
#include <atomic>
#include <iomanip>
#include <mutex>
#include <thread>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "opencv2/opencv.hpp"
#ifdef CV_BRIDGE_CPP
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

namespace fs = std::filesystem;

class ImgReceiverNode : public rclcpp::Node
{
public:
    ImgReceiverNode() : Node("img_receiver_node")
    {
        this->declare_parameter("save_num", 1);
        this->get_parameter("save_num", save_num_);
        this->declare_parameter("sub_topic", "/image_combine_raw");
        this->get_parameter("sub_topic", sub_topic_);
        this->declare_parameter("dir", "./data/calib_imgs");
        this->get_parameter("dir", dir_);
        this->declare_parameter("prefix", "img");
        this->get_parameter("prefix", prefix_);
        sub_ = this->create_subscription<sensor_msgs::msg::Image>(sub_topic_, 10, std::bind(&ImgReceiverNode::image_callback, this, std::placeholders::_1));
        RCLCPP_WARN(this->get_logger(), "Image collection node started! sub_topic: %s, save_num: %d, saved dir: %s, prefix: %s",
                    sub_topic_.data(), save_num_, dir_.data(), prefix_.data());
        if (!fs::exists(dir_))
        {
            if (!fs::create_directory(dir_))
            {
                RCLCPP_ERROR_STREAM(this->get_logger(), "\033[31m=> failed to create save dir: " << dir_ << "\033[0m");
            }
            else
            {
                RCLCPP_INFO_STREAM(this->get_logger(), "\033[31m=> create save dir: " << dir_ << "\033[0m");
            }
        }
        // check the save request raised by the input thread at a high rate,
        // so the cached image is saved right after Enter is pressed
        save_timer_ = this->create_wall_timer(std::chrono::milliseconds(20), std::bind(&ImgReceiverNode::check_save, this));
        input_thread_ = std::thread(&ImgReceiverNode::input_thread, this);
        RCLCPP_INFO(this->get_logger(), "\033[92m=> Press Enter to save the image...\033[0m");
    }

    ~ImgReceiverNode()
    {
        join_input_thread();
    }

    void join_input_thread()
    {
        // signal the input thread to stop, then wait for it; this makes Ctrl+C
        // (SIGINT -> executor spin returns) able to cleanly join the thread
        stop_.store(true);
        if (input_thread_.joinable())
        {
            input_thread_.join();
        }
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        RCLCPP_INFO_ONCE(this->get_logger(), "\033[31m=> Receive image, encoding: [%s]\033[0m", msg->encoding.c_str());

        // only cache the latest frame, so the saved image is always the one
        // captured closest to the moment the user presses Enter
        std::lock_guard<std::mutex> lock(latest_mtx_);
        latest_msg_ = msg;
    }

    // runs in a dedicated thread: polls stdin without blocking so the loop can
    // observe stop_ and exit on shutdown (previously a blocking std::cin.get()
    // kept this thread from ever terminating, which hung join() on Ctrl+C)
    void input_thread()
    {
        while (!stop_.load())
        {
            struct pollfd pfd;
            pfd.fd = STDIN_FILENO;
            pfd.events = POLLIN;
            pfd.revents = 0;
            int ret = poll(&pfd, 1, 100);  // 100 ms timeout, re-check stop_ each round
            if (ret < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                break;  // poll failed (e.g. stdin closed)
            }
            if (ret == 0)
            {
                continue;  // timeout, no input
            }

            char ch;
            ssize_t n = read(STDIN_FILENO, &ch, 1);
            if (n < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                break;  // read error
            }
            if (n == 0)
            {
                break;  // EOF
            }
            if (ch == '\n')
            {
                save_requested_.store(true);
                RCLCPP_INFO(this->get_logger(), "=> Enter key detected, will save on next check");
            }
        }
    }

    // decode the received image according to its ROS encoding into a savable
    // OpenCV Mat; returns false when the encoding is not supported
    bool decode(const sensor_msgs::msg::Image::SharedPtr msg, cv::Mat &out)
    {
        const int width = msg->width;
        const int height = msg->height;
        unsigned char *data = const_cast<unsigned char *>(msg->data.data());
        const std::string &enc = msg->encoding;

        if (enc == "nv12")
        {
            cv::Mat nv12(height + height / 2, width, CV_8UC1, data);
            cv::cvtColor(nv12, out, cv::COLOR_YUV2BGR_NV12);
        }
        else if (enc == "mono16")
        {
            out = cv::Mat(height, width, CV_16UC1, data);
        }
        else if (enc == "mono8")
        {
            out = cv::Mat(height, width, CV_8UC1, data);
        }
        else if (enc == "rgb8")
        {
            cv::Mat rgb(height, width, CV_8UC3, data);
            cv::cvtColor(rgb, out, cv::COLOR_RGB2BGR);
        }
        else if (enc == "bgr8")
        {
            out = cv::Mat(height, width, CV_8UC3, data);
        }
        else if (enc == "bgra8")
        {
            cv::Mat bgra(height, width, CV_8UC4, data);
            cv::cvtColor(bgra, out, cv::COLOR_BGRA2BGR);
        }
        else if (enc == "rgba8")
        {
            cv::Mat rgba(height, width, CV_8UC4, data);
            cv::cvtColor(rgba, out, cv::COLOR_RGBA2BGR);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "=> Unsupported image encoding [%s]", enc.c_str());
            return false;
        }
        return true;
    }

    // runs on a timer: saves the cached frame right after Enter was pressed,
    // independent of how fast the callback is consuming image messages
    void check_save()
    {
        // check the flag first so we don't consume the request unless we actually try to save
        if (!save_requested_.exchange(false))
        {
            return;
        }

        sensor_msgs::msg::Image::SharedPtr msg;
        {
            std::lock_guard<std::mutex> lock(latest_mtx_);
            msg = latest_msg_;
        }
        if (!msg)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "=> Enter pressed but no image received yet, skip saving");
            return;
        }

        cv::Mat out;
        if (!decode(msg, out))
        {
            return;
        }

        std::stringstream ss;
        ss << dir_ << "/" << prefix_ << "_" << std::setw(3) << std::setfill('0') << save_num_ << ".png";
        cv::imwrite(ss.str(), out);
        RCLCPP_INFO(this->get_logger(), "\033[92m=> Image saved as [%s], stamp: %d.%09u\033[0m",
                    ss.str().c_str(), msg->header.stamp.sec, msg->header.stamp.nanosec);
        ++save_num_;
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr save_timer_;
    std::thread input_thread_;
    int save_num_ = 1;
    std::string dir_ = "./data/calib_imgs";
    std::string sub_topic_ = "/image_combine_raw";
    std::string prefix_ = "img";
    std::mutex latest_mtx_;
    sensor_msgs::msg::Image::SharedPtr latest_msg_;
    std::atomic<bool> save_requested_{false};
    std::atomic<bool> stop_{false};
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImgReceiverNode>();
    // use a multi-threaded executor: the executor's threads run the image
    // callback and the save-check timer, while the node spawns its own thread
    // to watch stdin without stalling callback processing
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    node->join_input_thread();
    rclcpp::shutdown();
    return 0;
}
