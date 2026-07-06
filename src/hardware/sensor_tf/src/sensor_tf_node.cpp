#include <ros/ros.h>
#include <string>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <vector>

struct SensorParams {
  std::string name;
  std::vector<double> tf;
  bool use_quaternion{false};
  std::string parent;
  std::string child;
};

namespace {

double parseNumericValue(XmlRpc::XmlRpcValue value, const std::string& sensor_name,
                         int index) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    return static_cast<double>(value);
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    return static_cast<int>(value);
  }

  ROS_WARN("Invalid tf[%d] value for sensor %s, using default value (0.0)", index,
           sensor_name.c_str());
  return 0.0;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "sensor_tf_node");
  ros::NodeHandle nh;

  std::vector<SensorParams> sensors;
  XmlRpc::XmlRpcValue sensor_params;
  if (nh.getParam("sensors_tf", sensor_params)) {
    for (auto it = sensor_params.begin(); it != sensor_params.end(); ++it) {
      SensorParams sensor;
      sensor.name = it->first;
      if (it->second["tf"].getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_WARN("Invalid tf array for sensor %s, using default xyz+rpy zeros", sensor.name.c_str());
        sensor.tf.assign(6, 0.0);
      } else {
        const int tf_size = it->second["tf"].size();
        if (tf_size == 6 || tf_size == 7) {
          sensor.tf.resize(tf_size);
          sensor.use_quaternion = (tf_size == 7);
          for (int i = 0; i < tf_size; ++i) {
            sensor.tf[i] = parseNumericValue(it->second["tf"][i], sensor.name, i);
          }
        } else {
          ROS_WARN("Sensor %s tf size %d is unsupported, using default xyz+rpy zeros", sensor.name.c_str(), tf_size);
          sensor.tf.assign(6, 0.0);
        }
      }
      if (it->second["parent"].getType() == XmlRpc::XmlRpcValue::TypeString) {
        sensor.parent = static_cast<std::string>(it->second["parent"]);
      } else {
        ROS_WARN(
            "Invalid parent value for sensor %s, using default value ('world')",
            sensor.name.c_str());
        sensor.parent = "world";
      }
      if (it->second["child"].getType() == XmlRpc::XmlRpcValue::TypeString) {
        sensor.child = static_cast<std::string>(it->second["child"]);
      } else {
        ROS_WARN(
            "Invalid child value for sensor %s, using default value ('%s')",
            sensor.name.c_str(), sensor.name.c_str());
        sensor.child = sensor.name;
      }
      sensors.push_back(sensor);
    }
  } else {
    ROS_ERROR("Failed to load sensors parameters");
    return 1;
  }

  static tf2_ros::StaticTransformBroadcaster static_broadcaster;

  std::vector<geometry_msgs::TransformStamped> static_transforms;

  for (const auto &sensor : sensors) {
    geometry_msgs::TransformStamped transform;
    transform.header.stamp = ros::Time::now();
    transform.header.frame_id = sensor.parent;
    transform.child_frame_id = sensor.child;

    transform.transform.translation.x = sensor.tf[0];
    transform.transform.translation.y = sensor.tf[1];
    transform.transform.translation.z = sensor.tf[2];

    tf2::Quaternion quat;
    if (sensor.use_quaternion) {
      quat = tf2::Quaternion(sensor.tf[3], sensor.tf[4], sensor.tf[5], sensor.tf[6]);
      if (quat.length2() > 0.0) {
        quat.normalize();
      } else {
        ROS_WARN("Sensor %s has zero quaternion, using identity rotation", sensor.name.c_str());
        quat.setRPY(0.0, 0.0, 0.0);
      }
    } else {
      quat.setRPY(sensor.tf[3], sensor.tf[4], sensor.tf[5]);
    }
    transform.transform.rotation = tf2::toMsg(quat);

    static_transforms.push_back(transform);
  }

  static_broadcaster.sendTransform(static_transforms);
  ROS_INFO("Successfully published static transforms for all sensors.");

  ros::spin();

  return 0;
}