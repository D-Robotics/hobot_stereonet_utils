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
        sub_ = this->create_subscription<sensor_msgs::msg::Image>(sub_topic_, 10, std::bind(&ImgReceiverNode::image_callback, this, std::placeholders::_1));
        RCLCPP_WARN(this->get_logger(), "Stereo sensor image collection node started! sub_topic: %s, save_num: %d, saved dir: %s", sub_topic_.data(), save_num_, dir_.data());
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
        if (input_thread_.joinable())
        {
            input_thread_.join();
        }
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        RCLCPP_INFO_ONCE(this->get_logger(), "\033[31m=> Receive combine rgb img\033[0m");

        // check whether the image encoding is NV12
        if (msg->encoding != "nv12")
        {
            RCLCPP_ERROR(this->get_logger(), "=> Unrecognized image encoding [%s]", msg->encoding.c_str());
            return;
        }

        // only cache the latest frame, so the saved image is always the one
        // captured closest to the moment the user presses Enter
        std::lock_guard<std::mutex> lock(latest_mtx_);
        latest_msg_ = msg;
    }

    // runs in a dedicated thread: blocks on stdin and flags the next frame for saving
    void input_thread()
    {
        char ch;
        while (std::cin.get(ch))
        {
            if (ch == '\n')
            {
                save_requested_.store(true);
                RCLCPP_INFO(this->get_logger(), "=> Enter key detected, will save on next check");
            }
        }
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

        // get the width and height of the image
        int width = msg->width;
        int height = msg->height;

        // create a Mat object in NV12 format
        cv::Mat nv12_image(height + height / 2, width, CV_8UC1, const_cast<unsigned char *>(msg->data.data()));

        // convert nv12 image to bgr format
        cv::Mat bgr_image;
        cv::cvtColor(nv12_image, bgr_image, cv::COLOR_YUV2BGR_NV12);

        std::stringstream ss;
        ss << dir_ << "/combine_" << std::setw(3) << std::setfill('0') << save_num_ << ".png";
        cv::imwrite(ss.str(), bgr_image);
        RCLCPP_INFO(this->get_logger(), "\033[92m=> Image saved as [%s], stamp: %ld.%09ld\033[0m",
                    ss.str().c_str(), msg->header.stamp.sec, msg->header.stamp.nanosec);
        ++save_num_;
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr save_timer_;
    std::thread input_thread_;
    int save_num_ = 1;
    std::string dir_ = "./data/calib_imgs";
    std::string sub_topic_ = "/image_combine_raw";
    std::mutex latest_mtx_;
    sensor_msgs::msg::Image::SharedPtr latest_msg_;
    std::atomic<bool> save_requested_{false};
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImgReceiverNode>();
    // use a multi-threaded executor: the executor's threads run the image
    // callback and the save-check timer, while the node spawns its own thread
    // to block on stdin without stalling callback processing
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    node->join_input_thread();
    rclcpp::shutdown();
    return 0;
}