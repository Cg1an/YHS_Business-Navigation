#include <ros/ros.h>
#include <string>
#include <memory>

#include "yhs_can_control/common/can_control.h"
#include "yhs_can_control/chassis/fw_can_control.h"
#include "yhs_can_control/chassis/fr_can_control.h"
#include "yhs_can_control/chassis/dt_can_control.h"
#include "yhs_can_control/chassis/mk_can_control.h"

int main(int argc, char ** argv)
{
    ros::init(argc, argv, "yhs_can_control_node");
    ros::NodeHandle nh("~");
  
    std::string chassis_type;
    if (nh.getParam("/common/chassis_type", chassis_type)) {
    } else {
      nh.param("chassis_type", chassis_type, std::string("FW"));
    }
  
    ROS_INFO("Initializing yhs_can_control_node for chassis type: %s", chassis_type.c_str());

    std::shared_ptr<can_control::CanControl> controller;

    if (chassis_type == "FW") {
        controller = std::make_shared<can_control::FWCanControl>();
    }
    else if (chassis_type == "FR") {
        controller = std::make_shared<can_control::FRCanControl>();
    }
    else if (chassis_type == "MK") {
        controller = std::make_shared<can_control::MKCanControl>();
    }
    else if (chassis_type == "DGT" || chassis_type == "DT") {
        controller = std::make_shared<can_control::DTCanControl>();
    }
    else {
        ROS_ERROR("Invalid chassis type: '%s'. Supported types are: FW, FR, MK, DGT/DT.", chassis_type.c_str());
        return 1;
    }

    if (!controller->Run()) {
      ROS_ERROR("Failed to initialize CAN controller interface.");
      return 1;
    }
    ROS_INFO("YHS CAN Controller started successfully.");
    
    ros::MultiThreadedSpinner spinner(3);
    spinner.spin();
    
    controller->Stop();
    ROS_INFO("YHS CAN Controller stopped.");

    return 0;
}