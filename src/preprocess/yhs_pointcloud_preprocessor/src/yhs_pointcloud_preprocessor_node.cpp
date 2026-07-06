#include <chrono>
#include <memory>
#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include "yhs_pointcloud_preprocessor/distortion_corrector.h"
#include "yhs_pointcloud_preprocessor/one_row_cloud_publisher.h"
#include "yhs_pointcloud_preprocessor/outlier_remover.h"
#include "yhs_pointcloud_preprocessor/polygon_remover.h"

namespace yhs_pointcloud_preprocessor {

class PointcloudPreprocessorNode {
public:
  PointcloudPreprocessorNode() : nh_(), pnh_("~")
  {
    pnh_.param("enable_distortion_corrector", enable_distortion_corrector_, true);
    pnh_.param("enable_polygon_remover", enable_polygon_remover_, true);
    pnh_.param("enable_outlier_remover", enable_outlier_remover_, true);
    pnh_.param("enable_one_row_cloud", enable_one_row_cloud_, true);
    pnh_.param<std::string>("input_points_topic", input_points_topic_, std::string("/rslidar_points_init"));
    pnh_.param<std::string>("output_points_topic", output_points_topic_, std::string("/rslidar_points"));

    if (enable_distortion_corrector_) {
      ros::NodeHandle distortion_pnh(pnh_, "distortion_corrector");
      distortion_corrector_ = std::make_unique<DistortionCorrector>(nh_, distortion_pnh);
      sub_odom_ = nh_.subscribe(distortion_corrector_->inputOdomTopic(), 100, &PointcloudPreprocessorNode::odomCb, this);
      sub_imu_ = nh_.subscribe(distortion_corrector_->inputImuTopic(), 500, &PointcloudPreprocessorNode::imuCb, this);
    }

    if (enable_polygon_remover_) {
      ros::NodeHandle polygon_pnh(pnh_, "polygon_remover");
      polygon_remover_ = std::make_unique<PolygonRemover>(nh_, polygon_pnh);
    }

    if (enable_outlier_remover_) {
      ros::NodeHandle outlier_pnh(pnh_, "outlier_remover");
      outlier_remover_ = std::make_unique<OutlierRemover>(nh_, outlier_pnh);
    }

    pub_points_ = nh_.advertise<sensor_msgs::PointCloud2>(output_points_topic_, 10);
    if (enable_one_row_cloud_) {
      one_row_cloud_publisher_ = std::make_unique<OneRowCloudPublisher>(nh_, pnh_);
    }
    sub_points_ = nh_.subscribe(input_points_topic_, 5, &PointcloudPreprocessorNode::pointsCb, this);
  }

private:
  void odomCb(const nav_msgs::Odometry::ConstPtr & msg)
  {
    if (distortion_corrector_) {
      distortion_corrector_->processOdomMessage(msg);
    }
  }

  void imuCb(const sensor_msgs::Imu::ConstPtr & msg)
  {
    if (distortion_corrector_) {
      distortion_corrector_->processImuMessage(msg);
    }
  }

  void publishOneRowCloud(const sensor_msgs::PointCloud2 & source)
  {
    if (one_row_cloud_publisher_) {
      one_row_cloud_publisher_->publishCloud(source);
    }
  }

  void pointsCb(const sensor_msgs::PointCloud2::ConstPtr & msg)
  {
    if (!enable_distortion_corrector_ && !enable_polygon_remover_ && !enable_outlier_remover_) {
      pub_points_.publish(*msg);
      publishOneRowCloud(*msg);
      return;
    }

    sensor_msgs::PointCloud2 distortion_output;
    sensor_msgs::PointCloud2 polygon_output;
    sensor_msgs::PointCloud2 outlier_output;
    const sensor_msgs::PointCloud2 * current = msg.get();
    const sensor_msgs::PointCloud2 * one_row_source = msg.get();

    auto t0 = std::chrono::high_resolution_clock::now();

    if (distortion_corrector_) {
      if (!distortion_corrector_->undistortPointCloud(msg, distortion_output)) {
        return;
      }
      current = &distortion_output;
      one_row_source = &distortion_output;
    }

    auto t1 = std::chrono::high_resolution_clock::now();

    if (polygon_remover_) {
      if (!polygon_remover_->filterPointCloud(*current, polygon_output)) {
        return;
      }
      current = &polygon_output;
    }

    auto t2 = std::chrono::high_resolution_clock::now();

    if (outlier_remover_) {
      if (!outlier_remover_->filterPointCloud(*current, outlier_output)) {
        return;
      }
      current = &outlier_output;
    }

    auto t3 = std::chrono::high_resolution_clock::now();

    pub_points_.publish(*current);
    publishOneRowCloud(*one_row_source);

    const double cost_ms_1 = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(t1 - t0).count();
    const double cost_ms_2 = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(t2 - t1).count();
    const double cost_ms_3 = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(t3 - t2).count();
    // ROS_INFO("[PointcloudPreprocessor] Processing time: %.2f  distortion_corrector=%.2f ms, polygon_remover=%.2f ms, outlier_remover=%.2f ms", cost_ms_1 + cost_ms_2 + cost_ms_3, cost_ms_1, cost_ms_2, cost_ms_3);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  bool enable_distortion_corrector_{true};
  bool enable_polygon_remover_{true};
  bool enable_outlier_remover_{true};
  bool enable_one_row_cloud_{true};
  std::string input_points_topic_;
  std::string output_points_topic_;
  std::unique_ptr<DistortionCorrector> distortion_corrector_;
  std::unique_ptr<PolygonRemover> polygon_remover_;
  std::unique_ptr<OutlierRemover> outlier_remover_;
  std::unique_ptr<OneRowCloudPublisher> one_row_cloud_publisher_;
  ros::Subscriber sub_points_;
  ros::Subscriber sub_odom_;
  ros::Subscriber sub_imu_;
  ros::Publisher pub_points_;
};

}  // namespace yhs_pointcloud_preprocessor

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "yhs_pointcloud_preprocessor");
  yhs_pointcloud_preprocessor::PointcloudPreprocessorNode node;
  ros::spin();
  return 0;
}
