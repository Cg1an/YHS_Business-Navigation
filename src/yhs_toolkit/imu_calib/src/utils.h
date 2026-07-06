#ifndef __IMU_CALIB__UTILS_H__
#define __IMU_CALIB__UTILS_H__

#include <vector>
#include <ros/ros.h>
#include <iostream>
#include <string>

#define M_PI_CON 3.141592653589

namespace utils {

const std::string C_RESET  = "\033[0m";
const std::string C_RED    = "\033[31m";
const std::string C_GREEN  = "\033[32m";
const std::string C_YELLOW = "\033[33m";
const std::string C_WHITE  = "\033[0m";

class LogStream {
public:
  LogStream(const std::string& color, const std::string& prefix) {
    std::cout << color << prefix << " ";
  }

  ~LogStream() {
    std::cout << C_RESET;
  }

  template <typename T>
  LogStream& operator<<(const T& msg) {
    std::cout << msg;
    return *this;
  }

  LogStream& operator<<(std::ostream& (*os)(std::ostream&)) {
    std::cout << os;
    return *this;
  }
  
  typedef std::ios_base& (*IosBaseManip)(std::ios_base&);
  LogStream& operator<<(IosBaseManip manip) {
    std::cout << manip;
    return *this;
  }
};

// [-] Normal information (White)
inline LogStream Info() {
    return LogStream(C_WHITE, "[-]");
}

// [+] Debug information (Green)
inline LogStream Debug() {
    return LogStream(C_GREEN, "[+]");
}

// [!] Warning information (Yellow)
inline LogStream Warning() {
    return LogStream(C_YELLOW, "[!]");
}

// [*] Error information (Red)
inline LogStream Error() {
    return LogStream(C_RED, "[*]");
}

template <class T> T avg(const std::vector<T> datas) {
  T sum_data = T(0);
  for (auto data : datas)
    sum_data += data;
  return sum_data / datas.size();
}

template <typename T> T readParam(ros::NodeHandle &n, std::string name) {
  T ans;
  if (n.getParam(name, ans)) {
    Info() << "Loaded " << name << ": " << ans << std::endl;
  } else {
    Error() << "Failed to load " << name << std::endl;
    n.shutdown();
  }
  return ans;
}

} // namespace utils

#endif // __IMU_CALIB__UTILS_H__