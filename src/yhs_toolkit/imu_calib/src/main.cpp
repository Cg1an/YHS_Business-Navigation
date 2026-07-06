#include "acc/allan_acc.h"
#include "acc/fitallan_acc.h"
#include "gyr/allan_gyr.h"
#include "gyr/fitallan_gyr.h"
#include "utils.h"
#include <iostream>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <queue>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <ctime>
#include <cstdlib> 
#include <sys/stat.h>

std::mutex m_buf;

std::queue<sensor_msgs::ImuConstPtr> imu_buf;
imu_calib::AllanGyr *gyr_x;
imu_calib::AllanGyr *gyr_y;
imu_calib::AllanGyr *gyr_z;
imu_calib::AllanAcc *acc_x;
imu_calib::AllanAcc *acc_y;
imu_calib::AllanAcc *acc_z;
double start_t;
bool start = true;
bool end = false;
int max_time_min = 10;
std::string data_save_path;

bool init_flag = false;

void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg) {
  if (!init_flag) {
    utils::Info() << "receive imu data.\n" << std::endl;
    init_flag = true;
  }
  double time = imu_msg->header.stamp.toSec();
  gyr_x->pushRadPerSec(imu_msg->angular_velocity.x, time);
  gyr_y->pushRadPerSec(imu_msg->angular_velocity.y, time);
  gyr_z->pushRadPerSec(imu_msg->angular_velocity.z, time);
  acc_x->pushMPerSec2(imu_msg->linear_acceleration.x, time);
  acc_y->pushMPerSec2(imu_msg->linear_acceleration.y, time);
  acc_z->pushMPerSec2(imu_msg->linear_acceleration.z, time);

  if (start) {
    start_t = time;
    start = false;
  } else {
    double time_min = (time - start_t) / 60;
    if (time_min > max_time_min)
      end = true;
  }
}

void writeData1(const std::string sensor_name,
                const std::vector<double> &gyro_ts_x,
                const std::vector<double> &gyro_d) {
  std::ofstream out_t;
  std::ofstream out_x;
  out_t.open(data_save_path + "data_" + sensor_name + "_t.txt",
             std::ios::trunc);
  out_x.open(data_save_path + "data_" + sensor_name + "_x.txt",
             std::ios::trunc);
  out_t << std::setprecision(10);
  out_x << std::setprecision(10);
  for (unsigned int index = 0; index < gyro_ts_x.size(); ++index) {
    out_t << gyro_ts_x[index] << '\n';
    out_x << gyro_d[index] << '\n';
  }
  out_t.close();
  out_x.close();
}

void writeData3(const std::string sensor_name,
                const std::vector<double> &gyro_ts_x,
                const std::vector<double> &gyro_d_x,
                const std::vector<double> &gyro_d_y,
                const std::vector<double> &gyro_d_z) {
  std::ofstream out_t;
  std::ofstream out_x;
  std::ofstream out_y;
  std::ofstream out_z;
  out_t.open(data_save_path + "data_" + sensor_name + "_t.txt",
             std::ios::trunc);
  out_x.open(data_save_path + "data_" + sensor_name + "_x.txt",
             std::ios::trunc);
  out_y.open(data_save_path + "data_" + sensor_name + "_y.txt",
             std::ios::trunc);
  out_z.open(data_save_path + "data_" + sensor_name + "_z.txt",
             std::ios::trunc);
  out_t << std::setprecision(10);
  out_x << std::setprecision(10);
  out_y << std::setprecision(10);
  out_z << std::setprecision(10);

  for (int index = 0; index < gyro_ts_x.size(); ++index) {
    out_t << gyro_ts_x[index] << '\n';
    out_x << gyro_d_x[index] << '\n';
    out_y << gyro_d_y[index] << '\n';
    out_z << gyro_d_z[index] << '\n';
  }

  out_t.close();
  out_x.close();
  out_y.close();
  out_z.close();
}

void writeYAML(const std::string data_path, const std::string sensor_name,
               const imu_calib::FitAllanGyr &gyr_x, const imu_calib::FitAllanGyr &gyr_y,
               const imu_calib::FitAllanGyr &gyr_z, const imu_calib::FitAllanAcc &acc_x,
               const imu_calib::FitAllanAcc &acc_y, const imu_calib::FitAllanAcc &acc_z) {
  cv::FileStorage fs(data_path + sensor_name + "_imu_param.yaml",
                     cv::FileStorage::WRITE);

  fs << "type"
     << "IMU";

  fs << "name" << sensor_name;

  fs << "Gyr";
  fs << "{";
  fs << "unit"
     << " rad/s";

  fs << "avg";
  fs << "{";
  fs << std::string("gyr_n")
     << (gyr_x.getWhiteNoise() + gyr_y.getWhiteNoise() +
         gyr_z.getWhiteNoise()) /
            3;
  fs << std::string("gyr_w")
     << (gyr_x.getBiasInstability() + gyr_y.getBiasInstability() +
         gyr_z.getBiasInstability()) /
            3;

  fs << "}";

  fs << "x";
  fs << "{";
  fs << std::string("gyr_n") << gyr_x.getWhiteNoise();
  fs << std::string("gyr_w") << gyr_x.getBiasInstability();
  fs << "}";

  fs << "y";
  fs << "{";
  fs << std::string("gyr_n") << gyr_y.getWhiteNoise();
  fs << std::string("gyr_w") << gyr_y.getBiasInstability();
  fs << "}";

  fs << "z";
  fs << "{";
  fs << std::string("gyr_n") << gyr_z.getWhiteNoise();
  fs << std::string("gyr_w") << gyr_z.getBiasInstability();
  fs << "}";

  fs << "}";

  fs << "Acc";
  fs << "{";
  fs << "unit"
     << " m/s^2";

  fs << "avg";
  fs << "{";
  fs << std::string("acc_n")
     << (acc_x.getWhiteNoise() + acc_y.getWhiteNoise() +
         acc_z.getWhiteNoise()) /
            3;
  fs << std::string("acc_w")
     << (acc_x.getBiasInstability() + acc_y.getBiasInstability() +
         acc_z.getBiasInstability()) /
            3;
  fs << "}";

  fs << "x";
  fs << "{";
  fs << std::string("acc_n") << acc_x.getWhiteNoise();
  fs << std::string("acc_w") << acc_x.getBiasInstability();
  fs << "}";

  fs << "y";
  fs << "{";
  fs << std::string("acc_n") << acc_y.getWhiteNoise();
  fs << std::string("acc_w") << acc_y.getBiasInstability();
  fs << "}";

  fs << "z";
  fs << "{";
  fs << std::string("acc_n") << acc_z.getWhiteNoise();
  fs << std::string("acc_w") << acc_z.getBiasInstability();
  fs << "}";

  fs << "}";

  fs.release();
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "imu_allan_calib");
  ros::NodeHandle n("~");
  ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                 ros::console::levels::Debug);

  std::string IMU_TOPIC;
  std::string IMU_NAME;
  int max_cluster;

  IMU_TOPIC = utils::readParam<std::string>(n, "imu_topic");
  IMU_NAME = utils::readParam<std::string>(n, "imu_name");
  data_save_path = utils::readParam<std::string>(n, "data_save_path");
  max_time_min = utils::readParam<int>(n, "max_time_min");
  max_cluster = utils::readParam<int>(n, "max_cluster");

  std::cout << "\n";

  time_t rawtime;
  struct tm * timeinfo;
  char buffer[80];
  time (&rawtime);
  timeinfo = localtime(&rawtime);
  strftime(buffer, 80, "%Y%m%d_%H%M", timeinfo);
  std::string time_str(buffer);

  if (!data_save_path.empty() && data_save_path.back() != '/') {
    data_save_path += "/";
  }

  std::string base_dir = data_save_path + time_str + "/";
  std::string txt_save_path = base_dir + "data/";
  std::string yaml_save_path = base_dir + "result/";

  std::string cmd_txt = "mkdir -p " + txt_save_path;
  std::string cmd_yaml = "mkdir -p " + yaml_save_path;
  
  int ret1 = system(cmd_txt.c_str());
  int ret2 = system(cmd_yaml.c_str());
  
  if (ret1 != 0 || ret2 != 0) {
      utils::Error() << "Failed to create directories!" << std::endl;
      utils::Error() << "Please check permissions for path: " << data_save_path << std::endl;
  } else {
      utils::Info() << "Created output directory: " << base_dir << std::endl;
  }

  data_save_path = txt_save_path;

  ros::Subscriber sub_imu = n.subscribe(IMU_TOPIC,
      20000000, imu_callback, ros::TransportHints().tcpNoDelay());

  gyr_x = new imu_calib::AllanGyr("gyr x", max_cluster);
  gyr_y = new imu_calib::AllanGyr("gyr y", max_cluster);
  gyr_z = new imu_calib::AllanGyr("gyr z", max_cluster);
  acc_x = new imu_calib::AllanAcc("acc x", max_cluster);
  acc_y = new imu_calib::AllanAcc("acc y", max_cluster);
  acc_z = new imu_calib::AllanAcc("acc z", max_cluster);

  std::cout << "\n";
  utils::Info() << "wait for imu data." << std::endl;

  ros::Rate loop(100);
  while (!end) {
    loop.sleep();
    ros::spinOnce();
  }

  utils::Info() << "imu data collection finished.\n" << std::endl;

  gyr_x->calc();
  std::vector<double> gyro_v_x = gyr_x->getVariance();
  std::vector<double> gyro_d_x = gyr_x->getDeviation();
  std::vector<double> gyro_ts_x = gyr_x->getTimes();

  gyr_y->calc();
  std::vector<double> gyro_v_y = gyr_y->getVariance();
  std::vector<double> gyro_d_y = gyr_y->getDeviation();
  std::vector<double> gyro_ts_y = gyr_y->getTimes();

  gyr_z->calc();
  std::vector<double> gyro_v_z = gyr_z->getVariance();
  std::vector<double> gyro_d_z = gyr_z->getDeviation();
  std::vector<double> gyro_ts_z = gyr_z->getTimes();

  std::cout << "\nGyr X " << std::endl;
  imu_calib::FitAllanGyr fit_gyr_x(gyro_v_x, gyro_ts_x, gyr_x->getFreq());
  utils::Info() << "Bias " << gyr_x->getAvgValue() / 3600 << " degree/s\n" << std::endl;

  std::cout << "Gyr Y " << std::endl;
  imu_calib::FitAllanGyr fit_gyr_y(gyro_v_y, gyro_ts_y, gyr_y->getFreq());
  utils::Info() << "Bias " << gyr_y->getAvgValue() / 3600 << " degree/s\n" << std::endl;

  std::cout << "Gyr Z " << std::endl;
  imu_calib::FitAllanGyr fit_gyr_z(gyro_v_z, gyro_ts_z, gyr_z->getFreq());
  utils::Info() << "Bias " << gyr_z->getAvgValue() / 3600 << " degree/s\n" << std::endl;

  std::vector<double> gyro_sim_d_x = fit_gyr_x.calcSimDeviation(gyro_ts_x);
  std::vector<double> gyro_sim_d_y = fit_gyr_y.calcSimDeviation(gyro_ts_y);
  std::vector<double> gyro_sim_d_z = fit_gyr_z.calcSimDeviation(gyro_ts_z);

  writeData3(IMU_NAME + "_sim_gyr", gyro_ts_x, gyro_sim_d_x, gyro_sim_d_y,
             gyro_sim_d_z);
  writeData3(IMU_NAME + "_gyr", gyro_ts_x, gyro_d_x, gyro_d_y, gyro_d_z);

  acc_x->calc();
  std::vector<double> acc_v_x = acc_x->getVariance();
  std::vector<double> acc_d_x = acc_x->getDeviation();
  std::vector<double> acc_ts_x = acc_x->getTimes();

  acc_y->calc();
  std::vector<double> acc_v_y = acc_y->getVariance();
  std::vector<double> acc_d_y = acc_y->getDeviation();
  std::vector<double> acc_ts_y = acc_y->getTimes();

  acc_z->calc();
  std::vector<double> acc_v_z = acc_z->getVariance();
  std::vector<double> acc_d_z = acc_z->getDeviation();
  std::vector<double> acc_ts_z = acc_z->getTimes();

  std::cout << "\nAcc X " << std::endl;
  imu_calib::FitAllanAcc fit_acc_x(acc_v_x, acc_ts_x, acc_x->getFreq());

  std::cout << "Acc Y " << std::endl;
  imu_calib::FitAllanAcc fit_acc_y(acc_v_y, acc_ts_y, acc_y->getFreq());

  std::cout << "Acc Z " << std::endl;
  imu_calib::FitAllanAcc fit_acc_z(acc_v_z, acc_ts_z, acc_z->getFreq());

  std::vector<double> acc_sim_d_x = fit_acc_x.calcSimDeviation(acc_ts_x);
  std::vector<double> acc_sim_d_y = fit_acc_y.calcSimDeviation(acc_ts_x);
  std::vector<double> acc_sim_d_z = fit_acc_z.calcSimDeviation(acc_ts_x);

  writeData3(IMU_NAME + "_sim_acc", acc_ts_x, acc_sim_d_x, acc_sim_d_y,
             acc_sim_d_z);
  writeData3(IMU_NAME + "_acc", acc_ts_x, acc_d_x, acc_d_y, acc_d_z);

  writeYAML(yaml_save_path, IMU_NAME, fit_gyr_x, fit_gyr_y, fit_gyr_z,
            fit_acc_x, fit_acc_y, fit_acc_z);

  return 0;
}