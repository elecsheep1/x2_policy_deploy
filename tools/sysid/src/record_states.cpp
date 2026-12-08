#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

using JointArray = aimdk_msgs::msg::JointStateArray;
using Imu = sensor_msgs::msg::Imu;
using SteadyClock = std::chrono::steady_clock;

constexpr std::size_t TOPIC_COUNT = 5;

const std::array<std::string, TOPIC_COUNT> TOPICS = {
    "/aima/hal/joint/arm/state",
    "/aima/hal/joint/leg/state",
    "/aima/hal/joint/waist/state",
    "/aima/hal/imu/torso/state",
    "/aima/hal/imu/chest/state",
};

const std::array<std::string, TOPIC_COUNT> FILES = {
    "arm.csv",
    "leg.csv",
    "waist.csv",
    "imu_torso.csv",
    "imu_chest.csv",
};

// CSV 字符串转义，防止名称或 frame_id 含逗号。
std::string csv_quote(const std::string &text)
{
    std::string result = "\"";
    for (char c : text) {
        if (c == '"') {
            result += '"';
        }
        result += c;
    }
    result += '"';
    return result;
}

int64_t steady_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
                SteadyClock::now().time_since_epoch())
        .count();
}

int64_t wall_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch())
        .count();
}

class StateRecorder : public rclcpp::Node
{
public:
    StateRecorder()
        : Node("x2_sysid_state_recorder")
    {
        const auto output = declare_parameter<std::string>("output", "");
        duration_s_ = declare_parameter<double>("duration_s", 60.0);
        const auto capacity =
            declare_parameter<int64_t>("queue_capacity", 10000);

        if (output.empty()) {
            throw std::runtime_error("必须指定 output 参数");
        }
        if (!std::isfinite(duration_s_) || duration_s_ <= 0.0) {
            throw std::runtime_error("duration_s 必须为正的有限数");
        }
        if (capacity <= 0) {
            throw std::runtime_error("queue_capacity 必须大于零");
        }

        capacity_ = static_cast<std::size_t>(capacity);
        output_dir_ = std::filesystem::absolute(output);

        // 拒绝覆盖已有采集目录。
        if (!std::filesystem::create_directories(output_dir_)) {
            throw std::runtime_error(
                "输出目录已经存在：" + output_dir_.string());
        }

        for (std::size_t i = 0; i < TOPIC_COUNT; ++i) {
            files_[i].exceptions(
                std::ios::badbit | std::ios::failbit);
            files_[i].open(output_dir_ / FILES[i]);

            if (i < 3) {
                files_[i]
                    << "receive_steady_ns,receive_wall_ns,"
                    << "stamp_sec,stamp_nanosec,"
                    << "meas_sec,meas_nanosec,sequence,frame_id,"
                    << "group_state,joint_count,joint_index,"
                    << "joint_name,position,velocity,effort,error_code\n";
            } else {
                files_[i]
                    << "receive_steady_ns,receive_wall_ns,"
                    << "stamp_sec,stamp_nanosec,frame_id,"
                    << "qx,qy,qz,qw,"
                    << "wx,wy,wz,ax,ay,az";

                for (const auto &prefix :
                    {"orientation_cov", "angular_cov", "linear_cov"}) {
                    for (int k = 0; k < 9; ++k) {
                        files_[i] << "," << prefix << "_" << k;
                    }
                }
                files_[i] << "\n";
            }
        }

        rclcpp::QoS qos(rclcpp::KeepLast(100));
        qos.best_effort();
        qos.durability_volatile();

        for (std::size_t i = 0; i < 3; ++i) {
            joint_subs_[i] = create_subscription<JointArray>(
                TOPICS[i], qos,
                [this, i](JointArray::ConstSharedPtr msg) {
                    record_joint(i, *msg);
                });
        }

        for (std::size_t k = 0; k < 2; ++k) {
            const std::size_t i = k + 3;
            imu_subs_[k] = create_subscription<Imu>(
                TOPICS[i], qos,
                [this, i](Imu::ConstSharedPtr msg) {
                    record_imu(i, *msg);
                });
        }

        start_ns_ = steady_ns();
        start_wall_ns_ = wall_ns();

        // 定时检查持续时间与写盘线程错误。
        timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() {
                if (failed_.load()) {
                    RCLCPP_ERROR(
                        get_logger(), "写盘失败，停止采集");
                    rclcpp::shutdown();
                    return;
                }

                if (elapsed_s() >= duration_s_) {
                    rclcpp::shutdown();
                }
            });

        // 最后启动线程，避免构造中途异常遗留线程。
        writer_ = std::thread(&StateRecorder::write_loop, this);

        RCLCPP_INFO(
            get_logger(), "只读采集启动，输出：%s",
            output_dir_.string().c_str());
    }

    ~StateRecorder() override
    {
        stop();
    }

    bool failed() const
    {
        return failed_.load();
    }

    void stop()
    {
        if (stopped_) {
            return;
        }
        stopped_ = true;

        // main 中 spin 已结束，不再进入订阅回调。
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closing_ = true;
        }
        ready_.notify_one();

        if (writer_.joinable()) {
            writer_.join();
        }

        // flush/close 异常也必须反映到 summary。
        for (auto &file : files_) {
            try {
                file.flush();
                file.close();
            } catch (const std::exception &e) {
                failed_.store(true);
                if (error_.empty()) {
                    error_ = e.what();
                }
            }
            file.exceptions(std::ios::goodbit);
        }

        try {
            std::ofstream summary(output_dir_ / "summary.txt");
            summary.exceptions(
                std::ios::badbit | std::ios::failbit);

            const double duration = elapsed_s();
            summary << std::setprecision(17)
                    << "duration_s=" << duration << "\n"
                    << "started_wall_ns=" << start_wall_ns_ << "\n"
                    << "requested_duration_s=" << duration_s_ << "\n"
                    << "write_failed=" << failed_.load() << "\n"
                    << "error=" << error_ << "\n"
                    << "max_queue_size=" << max_queue_size_ << "\n";

            for (std::size_t i = 0; i < TOPIC_COUNT; ++i) {
                summary
                    << TOPICS[i]
                    << " received=" << received_[i].load()
                    << " written=" << written_[i].load()
                    << " queue_dropped=" << dropped_[i].load()
                    << " average_receive_hz="
                    << received_[i].load() / duration
                    << "\n";
            }
            summary.close();
        } catch (const std::exception &e) {
            failed_.store(true);
            std::cerr << "保存 summary 失败：" << e.what() << "\n";
        }

        std::cout << "采集结束：" << output_dir_ << "\n";
    }

private:
    struct Item {
        std::size_t topic;
        std::string text;
    };

    double elapsed_s() const
    {
        return static_cast<double>(steady_ns() - start_ns_) / 1e9;
    }

    void enqueue(std::size_t topic, std::string text)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);

            if (closing_ || failed_.load() ||
                queue_.size() >= capacity_) {
                ++dropped_[topic];
                return;
            }

            queue_.push_back(Item{topic, std::move(text)});
            if (queue_.size() > max_queue_size_) {
                max_queue_size_ = queue_.size();
            }
        }
        ready_.notify_one();
    }

    void record_joint(std::size_t topic, const JointArray &msg)
    {
        const int64_t receive_steady = steady_ns();
        const int64_t receive_wall = wall_ns();
        ++received_[topic];

        std::ostringstream prefix;
        prefix << receive_steady << "," << receive_wall << ","
                << msg.header.stamp.sec << ","
                << msg.header.stamp.nanosec << ","
                << msg.header.meas_stamp.sec << ","
                << msg.header.meas_stamp.nanosec << ","
                << msg.header.sequence << ","
                << csv_quote(msg.header.frame_id) << ","
                << static_cast<int>(msg.state.value) << ","
                << msg.joints.size();

        std::ostringstream rows;
        rows << std::setprecision(17);

        for (std::size_t j = 0; j < msg.joints.size(); ++j) {
            const auto &joint = msg.joints[j];

            rows << prefix.str() << "," << j << ","
                    << csv_quote(joint.name) << ","
                    << joint.position << ","
                    << joint.velocity << ","
                    << joint.effort << ","
                    << joint.error_code << "\n";
        }

        // 空数组也保留一条，以免隐藏异常消息。
        if (msg.joints.empty()) {
            rows << prefix.str() << ",-1,\"\",nan,nan,nan,-1\n";
        }

        // 一条 ROS 消息作为一个队列项，关节行一起写入。
        enqueue(topic, rows.str());
    }

    void record_imu(std::size_t topic, const Imu &msg)
    {
        const int64_t receive_steady = steady_ns();
        const int64_t receive_wall = wall_ns();
        ++received_[topic];

        std::ostringstream row;
        row << std::setprecision(17)
            << receive_steady << "," << receive_wall << ","
            << msg.header.stamp.sec << ","
            << msg.header.stamp.nanosec << ","
            << csv_quote(msg.header.frame_id) << ","
            << msg.orientation.x << ","
            << msg.orientation.y << ","
            << msg.orientation.z << ","
            << msg.orientation.w << ","
            << msg.angular_velocity.x << ","
            << msg.angular_velocity.y << ","
            << msg.angular_velocity.z << ","
            << msg.linear_acceleration.x << ","
            << msg.linear_acceleration.y << ","
            << msg.linear_acceleration.z;

        for (double value : msg.orientation_covariance) {
            row << "," << value;
        }
        for (double value : msg.angular_velocity_covariance) {
            row << "," << value;
        }
        for (double value : msg.linear_acceleration_covariance) {
            row << "," << value;
        }

        row << "\n";
        enqueue(topic, row.str());
    }

    void write_loop()
    {
        while (true) {
            Item item;

            {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [this]() {
                    return closing_ || !queue_.empty();
                });

                if (queue_.empty()) {
                    if (closing_) {
                        return;
                    }
                    continue;
                }

                item = std::move(queue_.front());
                queue_.pop_front();
            }

            if (failed_.load()) {
                ++dropped_[item.topic];
                continue;
            }

            try {
                files_[item.topic] << item.text;
                ++written_[item.topic];
            } catch (const std::exception &e) {
                error_ = e.what();
                failed_.store(true);
                ++dropped_[item.topic];
            }
        }
    }

    std::filesystem::path output_dir_;
    std::array<std::ofstream, TOPIC_COUNT> files_;

    std::array<std::atomic<uint64_t>, TOPIC_COUNT> received_{};
    std::array<std::atomic<uint64_t>, TOPIC_COUNT> written_{};
    std::array<std::atomic<uint64_t>, TOPIC_COUNT> dropped_{};

    std::array<rclcpp::Subscription<JointArray>::SharedPtr, 3>
        joint_subs_;
    std::array<rclcpp::Subscription<Imu>::SharedPtr, 2>
        imu_subs_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Item> queue_;
    std::thread writer_;

    std::size_t capacity_{10000};
    std::size_t max_queue_size_{0};

    std::atomic<bool> failed_{false};
    bool closing_{false};
    bool stopped_{false};
    std::string error_;

    double duration_s_{60.0};
    int64_t start_ns_{0};
    int64_t start_wall_ns_{0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;

    try {
        auto node = std::make_shared<StateRecorder>();

        // 单线程执行器：订阅回调串行，写盘在独立线程。
        rclcpp::spin(node);

        node->stop();
        result = node->failed() ? 2 : 0;
    } catch (const std::exception &e) {
        std::cerr << "采集器异常：" << e.what() << "\n";
        result = 1;
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return result;
}