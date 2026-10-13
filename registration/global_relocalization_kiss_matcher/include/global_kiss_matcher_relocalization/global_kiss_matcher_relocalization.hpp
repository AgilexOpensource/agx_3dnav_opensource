#ifndef GLOBAL_KISS_MATCHER_RELOCALIZATION_HPP_
#define GLOBAL_KISS_MATCHER_RELOCALIZATION_HPP_

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "pcl/io/pcd_io.h"
#include "pcl/filters/voxel_grid.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "slam/loop_closure.h"
#include "global_kiss_matcher_relocalization/packet.hpp"

namespace global_kiss_matcher_relocalization
{

class GlobalKissMatcherRelocalizationNode : public rclcpp::Node
{
public:
  explicit GlobalKissMatcherRelocalizationNode(const rclcpp::NodeOptions & options);

private:
  void declareParameters();
  kiss_matcher::LoopClosureConfig createLoopClosureConfig();
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void loadGlobalMap(const std::string & file_name);
  void performRegistration();
  void publishResult(const Eigen::Isometry3d & result);
  void publishValidity(bool valid);
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void triggerGlobalRelocalization(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  bool isConsistentResult(
    const Eigen::Isometry3d & previous, const Eigen::Isometry3d & candidate) const;
  bool isConsistentInitialResult(
    const Eigen::Isometry3d & previous, const Eigen::Isometry3d & candidate) const;
  bool tryKissAlignment(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & source_cloud,
    Eigen::Isometry3d & pose_out,
    size_t & inliers_out);
  bool tryGicpAlignment(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & source_cloud,
    const Eigen::Isometry3d & initial_guess,
    Eigen::Isometry3d & pose_out,
    bool use_multiresolution);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr result_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr global_relocalization_srv_;

  RelocState reloc_state_;  // 重定位状态机
  double global_leaf_size_;
  double registered_leaf_size_;
  double coarse_leaf_size_;
  double medium_leaf_size_;
  double fine_leaf_size_;

  int num_threads_;
  int num_neighbors_;
  double max_dist_sq_;
  double voxel_resolution_;
  int accumulation_window_size_;
  size_t max_accumulated_points_;
  size_t accumulated_point_count_ = 0;
  int global_initialization_period_ms_;
  int tracking_period_ms_;
  int recovery_period_ms_;
  int initial_confirmation_count_;
  int initial_confirmation_min_new_scans_;
  double initial_confirmation_translation_delta_;
  double initial_confirmation_rotation_delta_;
  double initial_result_max_translation_delta_;
  double initial_result_max_rotation_delta_;
  double max_result_translation_delta_;
  double max_result_rotation_delta_;
  int recovery_confirmation_count_;
  int recovery_confirmation_min_new_scans_;
  double recovery_confirmation_translation_delta_;
  double recovery_confirmation_rotation_delta_;
  std::vector<double> init_pose_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;
  std::string current_scan_frame_id_;
  std::string input_cloud_topic_;
  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> scan_window_;
  pcl::PointCloud<PointType>::Ptr kiss_target_;

  pcl::PointCloud<pcl::PointCovariance>::Ptr target_;
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> target_tree_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr coarse_target_;
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> coarse_target_tree_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr medium_target_;
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> medium_target_tree_;

  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  rclcpp::TimerBase::SharedPtr register_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // KISSMatcher global initialization
  std::shared_ptr<kiss_matcher::LoopClosure> reg_module_;
  bool initial_aligned_ = false;
  bool use_global_initialization_;
  bool use_kiss_recovery_;
  bool verify_kiss_with_gicp_;
  int gicp_max_iterations_;
  double gicp_translation_epsilon_;
  double gicp_rotation_epsilon_;
  double gicp_min_inlier_ratio_;
  double gicp_max_error_per_inlier_;
  double coarse_max_dist_sq_;
  double medium_max_dist_sq_;
  double coarse_gicp_min_inlier_ratio_;
  double medium_gicp_min_inlier_ratio_;
  int gicp_min_consecutive_successes_;
  int gicp_fail_count_ = 0;
  int gicp_success_count_ = 0;
  int gicp_max_consecutive_failures_;
  int recovery_min_points_;
  double recovery_cooldown_sec_;
  rclcpp::Time last_recovery_attempt_time_;
  bool has_valid_pose_ = false;

  std::mutex cloud_mutex_;
  std::mutex state_mutex_;
  std::atomic_bool registration_busy_{false};
  uint64_t state_revision_ = 0;
  std::chrono::steady_clock::time_point last_registration_attempt_{};
  uint64_t scan_sequence_ = 0;
  Eigen::Isometry3d pending_initial_result_ = Eigen::Isometry3d::Identity();
  int pending_initial_count_ = 0;
  uint64_t pending_initial_scan_sequence_ = 0;
  Eigen::Isometry3d pending_recovery_result_ = Eigen::Isometry3d::Identity();
  int pending_recovery_count_ = 0;
  uint64_t pending_recovery_scan_sequence_ = 0;
};

}  // namespace global_kiss_matcher_relocalization

#endif  // GLOBAL_KISS_MATCHER_RELOCALIZATION_HPP_
