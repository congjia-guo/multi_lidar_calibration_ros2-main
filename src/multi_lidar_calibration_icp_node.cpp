#include <multi_lidar_calibration/multi_lidar_calibration_icp.hpp>

int main(int argc, char ** argv)
{ 
  ros::init(argc, argv, "multi_lidar_calibration_icp");
  calibration::multi_lidar_calibration_icp::MultiLidarCalibrationIcp node;
  ros::spin();
  return 0;
}