#include <multi_lidar_calibration/multi_lidar_calibration_ndt.hpp>

int main(int argc, char ** argv)
{ 
  ros::init(argc, argv, "multi_lidar_calibration_ndt");
  calibration::multi_lidar_calibration_ndt::MultiLidarCalibrationNdt node;
  ros::spin();
  return 0;
}