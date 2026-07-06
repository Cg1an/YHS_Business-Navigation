#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <unordered_set>
#include <iostream>
#include <iomanip>
#include <linux/input.h>

template<typename T>
T clamp(const T& value, const T& min, const T& max) {
    return (value < min) ? min : (value > max) ? max : value;
}

// 键码定义
#define KEY_W 17
#define KEY_A 30
#define KEY_S 31
#define KEY_D 32
#define KEY_I 23
#define KEY_K 37
#define KEY_J 36
#define KEY_L 38

class KeyboardTeleop {
public:
    KeyboardTeleop(const std::string& device_path, const std::string& topic_name)
        : linear_speed_(0.3), angular_speed_(1.0) {

        pub_ = nh_.advertise<geometry_msgs::Twist>(topic_name, 1);

        fd_ = open(device_path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd_ == -1) {
            ROS_ERROR("无法打开设备 %s", device_path.c_str());
            throw std::runtime_error("无法打开输入设备");
        }

        // 禁用终端回显
        tcgetattr(STDIN_FILENO, &old_termios_);
        termios new_termios = old_termios_;
        new_termios.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_termios);

        print_instructions();
        update_speed_display(true);
    }

    ~KeyboardTeleop() {
        if (fd_ != -1) close(fd_);
        tcsetattr(STDIN_FILENO, TCSANOW, &old_termios_);

        geometry_msgs::Twist twist;
        pub_.publish(twist);
    }

    void run() {
        ros::Rate rate(20);
        while (ros::ok()) {
            process_key_events();
            publish_cmd_vel();
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher pub_;
    int fd_;
    termios old_termios_;
    double linear_speed_;
    double angular_speed_;
    std::unordered_set<int> keys_pressed_;

    void print_instructions() {
        std::cout << "=== 键盘控制机器人 ===\n"
                  << "控制:\n"
                  << "  移动:    W ↑    A ←    S ↓    D →\n"
                  << "  组合键:  WA(左前) WD(右前) SA(左后) SD(右后)\n"
                  << "  调速:\n"
                  << "    I:增加线速度   K:减少线速度\n"
                  << "    J:增加角速度   L:减少角速度\n"
                  << "  退出:    Ctrl+C\n"
                  << "=============================\n";
    }

    void update_speed_display(bool first_time = false) {
        if (!first_time) {
            std::cout << "\033[F\033[2K";
        }
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "当前线速度设置: " << linear_speed_ << " m/s    当前角速度设置: " << angular_speed_ << " rad/s\n";
        std::cout << std::flush;
    }

    void process_key_events() {
        struct input_event ev;
        bool speed_changed = false;

        while (true) {
            ssize_t n = read(fd_, &ev, sizeof(ev));
            if (n <= 0) break;

            if (ev.type == EV_KEY) {
                if (ev.code == KEY_W || ev.code == KEY_A || 
                    ev.code == KEY_S || ev.code == KEY_D) {
                    if (ev.value == 1) keys_pressed_.insert(ev.code);
                    else if (ev.value == 0) keys_pressed_.erase(ev.code);
                }

                if (ev.value == 1) {
                    if (ev.code == KEY_I) {
                        linear_speed_ = clamp(linear_speed_ + 0.05, 0.0, 1.0);
                        speed_changed = true;
                    } else if (ev.code == KEY_K) {
                        linear_speed_ = clamp(linear_speed_ - 0.05, 0.0, 1.0);
                        speed_changed = true;
                    } else if (ev.code == KEY_J) {
                        angular_speed_ = clamp(angular_speed_ + 0.1, 0.0, 1.0);
                        speed_changed = true;
                    } else if (ev.code == KEY_L) {
                        angular_speed_ = clamp(angular_speed_ - 0.1, 0.0, 1.0);
                        speed_changed = true;
                    }
                }
            }
        }

        if (speed_changed) update_speed_display();
    }

    void publish_cmd_vel() {
        geometry_msgs::Twist twist;

        bool w = keys_pressed_.count(KEY_W);
        bool a = keys_pressed_.count(KEY_A);
        bool s = keys_pressed_.count(KEY_S);
        bool d = keys_pressed_.count(KEY_D);

        if (w && a) {
            twist.linear.x = linear_speed_;
            twist.angular.z = angular_speed_;
        } else if (w && d) {
            twist.linear.x = linear_speed_;
            twist.angular.z = -angular_speed_;
        } else if (s && a) {
            twist.linear.x = -linear_speed_;
            twist.angular.z = -angular_speed_;
        } else if (s && d) {
            twist.linear.x = -linear_speed_;
            twist.angular.z = angular_speed_;
        } else if (w) {
            twist.linear.x = linear_speed_;
        } else if (s) {
            twist.linear.x = -linear_speed_;
        } else if (a) {
            twist.angular.z = angular_speed_;
        } else if (d) {
            twist.angular.z = -angular_speed_;
        }

        pub_.publish(twist);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "keyboard_teleop");

    std::string device_path = "/dev/input/event2";
    std::string topic_name = "/cmd_vel_app";

    if (argc >= 2) device_path = argv[1];
    if (argc >= 3) topic_name = argv[2];

    try {
        KeyboardTeleop teleop(device_path, topic_name);
        teleop.run();
    } catch (const std::exception& e) {
        ROS_ERROR("%s", e.what());
        return -1;
    }

    return 0;
}

