#include <multi_lidar_calibration/multi_lidar_calibration_ndt.hpp>

namespace calibration
{
namespace multi_lidar_calibration_ndt
{

MultiLidarCalibrationNdt::MultiLidarCalibrationNdt()
: pnh_("~"),
  pointcloud_source_sub_(pnh_, "input/source_pointcloud", 10),
  pointcloud_target_sub_(pnh_, "input/target_pointcloud", 10),
  sync_(SyncPolicy(10), pointcloud_source_sub_, pointcloud_target_sub_)
{
  sync_.setMaxIntervalDuration(ros::Duration(1.0));
  // initialize parameters of node
  if (!pnh_.getParam("initial_pose", param_.initial_pose)) {
    param_.initial_pose = {0.0, 0.0, 0.0, 0.0, 1.57, 0.0};
  }
  pnh_.param("leaf_size", param_.leaf_size, 0.1);
  pnh_.param("max_iteration", param_.max_iteration, 100);
  pnh_.param("transform_epsilon", param_.transform_epsilon, 0.01);
  pnh_.param("step_size", param_.step_size, 0.1);
  pnh_.param("resolution", param_.resolution, 0.5);

  approximate_voxel_filter_.setLeafSize(param_.leaf_size, param_.leaf_size, param_.leaf_size);

  ndt_.setMaximumIterations(param_.max_iteration);
  ndt_.setTransformationEpsilon(param_.transform_epsilon);
  ndt_.setStepSize(param_.step_size);
  ndt_.setResolution(param_.resolution);

  Eigen::Translation3f initial_translation(
    param_.initial_pose.at(0), param_.initial_pose.at(1), param_.initial_pose.at(2));

  Eigen::AngleAxisf initial_rotation_x(param_.initial_pose.at(3), Eigen::Vector3f::UnitX());
	Eigen::AngleAxisf initial_rotation_y(param_.initial_pose.at(4), Eigen::Vector3f::UnitY());
	Eigen::AngleAxisf initial_rotation_z(param_.initial_pose.at(5), Eigen::Vector3f::UnitZ());
  current_transform_mtraix_ =
    (initial_translation * initial_rotation_x * initial_rotation_y * initial_rotation_z)
      .matrix();
  std::cout << "initial guess: " << std::endl << current_transform_mtraix_ << std::endl;

  // tf2 broadcaster
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();

  sync_.registerCallback(std::bind(
    &MultiLidarCalibrationNdt::callbackLidars, this, std::placeholders::_1,
    std::placeholders::_2));
}

MultiLidarCalibrationNdt::~MultiLidarCalibrationNdt()
{
}

void MultiLidarCalibrationNdt::callbackLidars(
    const sensor_msgs::PointCloud2ConstPtr & point_1,
    const sensor_msgs::PointCloud2ConstPtr & point_2)
{
  ros::Time start_time = ros::Time::now();
  pcl::PointCloud<pcl::PointXYZI>::Ptr source_pointcloud(new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr target_pointcloud (new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr final_pointcloud (new pcl::PointCloud<pcl::PointXYZI>);

  pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_source_pointcloud(
    new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_target_pointcloud(
    new pcl::PointCloud<pcl::PointXYZI>);

  pcl::fromROSMsg(*point_1, *source_pointcloud);
  pcl::fromROSMsg(*point_2, *target_pointcloud);

  approximate_voxel_filter_.setInputCloud(target_pointcloud);
  approximate_voxel_filter_.filter(*filtered_target_pointcloud);

  ndt_.setInputSource(filtered_target_pointcloud);
  ndt_.setInputTarget(source_pointcloud);

  ndt_.align(*final_pointcloud, current_transform_mtraix_);

  if (ndt_.hasConverged())
  {
    current_transform_mtraix_ = ndt_.getFinalTransformation();
    std::cout << "NDT converged." << std::endl
              << "The score is " << ndt_.getFitnessScore() << std::endl;
    std::cout << "Transformation matrix:" << std::endl;
    std::cout << current_transform_mtraix_ << std::endl;
    Eigen::Matrix3f rotation_matrix = current_transform_mtraix_.block(0, 0, 3, 3);
    Eigen::Vector3f translation_vector = current_transform_mtraix_.block(0, 3, 3, 1);
    std::cout << "This transformation can be replicated using:" << std::endl;
    std::cout << "rosrun tf2_ros static_transform_publisher " << translation_vector.transpose()
              << " " << rotation_matrix.eulerAngles(2,1,0).transpose() << " " << point_1->header.frame_id.c_str() 
              << " " << point_2->header.frame_id.c_str() << std::endl;

    Eigen::Quaternionf q(rotation_matrix);
    geometry_msgs::TransformStamped t;
    t.header.stamp = point_1->header.stamp;
    t.header.frame_id = point_1->header.frame_id;
    t.child_frame_id = point_2->header.frame_id;
    t.transform.translation.x = translation_vector[0];
    t.transform.translation.y = translation_vector[1];
    t.transform.translation.z = translation_vector[2];
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(t);
  }
  ros::Time end_time = ros::Time::now();
  std::cout << "process time: " << (end_time - start_time).toSec() * 1000.0 << "ms.\n";
}

} // namespace multi_lidar_calibration_ndt
} // calibration 