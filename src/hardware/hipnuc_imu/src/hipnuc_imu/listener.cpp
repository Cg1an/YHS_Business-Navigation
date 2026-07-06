#include <iostream>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

int main(int argc, char **argv) {
  ros::init(argc, argv, "hipnuc_imu_listener");
  ros::NodeHandle n;
  execlp("rostopic", "rostopic", "echo", "/imu_data", NULL);

  ros::spin();
}
