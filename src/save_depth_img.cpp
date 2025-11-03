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

namespace fs = std::filesystem;

class ImgReceiverNode : public rclcpp::Node
{
public:
    ImgReceiverNode() : Node("img_receiver_node")
    {
        this->declare_parameter("save_num", 1);
        this->get_parameter("save_num", save_num_);
        this->declare_parameter("key", false);
        this->get_parameter("key", key_);
        dir_ = this->declare_parameter("dir", dir_);
        sub_ = this->create_subscription<sensor_msgs::msg::Image>(sub_topic_, 10, std::bind(&ImgReceiverNode::image_callback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Depth image collection node started! sub_topic: %s, save_num: %d, saved dir: %s", sub_topic_.data(), save_num_, dir_.data());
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
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        RCLCPP_INFO_ONCE(this->get_logger(), "\033[31m=> Receive depth img\033[0m");
        // 当前接收时间
        rclcpp::Time now = this->get_clock()->now();
        // 消息内的时间戳
        rclcpp::Time stamp = msg->header.stamp;
        // 计算延迟（秒）
        double delay = (now - stamp).seconds();
        RCLCPP_INFO(this->get_logger(), "-+ depth msg: sec = %.5f", stamp.seconds());
        RCLCPP_INFO(this->get_logger(), "-+ system: sec = %.5f", now.seconds());
        RCLCPP_INFO(this->get_logger(), "=> delay: %.5f seconds", delay);
        RCLCPP_INFO(this->get_logger(), "=> ==========================");

        // check whether the image encoding is NV12
        if (msg->encoding != "mono16")
        {
            RCLCPP_ERROR(this->get_logger(), "=> Unrecognized image encoding [%s]", msg->encoding.c_str());
            return;
        }

        // get the width and height of the image
        int width = msg->width;
        int height = msg->height;

        // create a Mat object in NV12 format
        cv::Mat depth_image(height, width, CV_16UC1, const_cast<unsigned char *>(msg->data.data()));

        // detect the keyboard and press the enter key
        RCLCPP_INFO_ONCE(this->get_logger(), "\033[92m=> Press Enter to save the image...\033[0m");
        if (key_ && std::cin.get() == '\n')
        {
            std::stringstream ss;
            ss << dir_ << "/depth_" << std::setw(3) << std::setfill('0') << save_num_ << ".png";
            cv::imwrite(ss.str(), depth_image);
            RCLCPP_INFO(this->get_logger(), "\033[92m=> Image saved as [%s]\033[0m", ss.str().c_str());
            save_num_++;
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    int save_num_ = 1;
    std::string dir_ = "./data/depth_imgs";
    std::string sub_topic_ = "/StereoNetNode/stereonet_depth";
    bool key_ = false;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImgReceiverNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}