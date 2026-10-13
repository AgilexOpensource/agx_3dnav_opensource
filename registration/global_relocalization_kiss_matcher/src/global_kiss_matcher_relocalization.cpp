/**
 * @brief KISSMatcher 与 small_gicp 融合的全局激光重定位节点
 *
 * @details
 * 核心思想:
 * 启动时使用 KISSMatcher 做无初值全局粗配准，获得初始 map -> odom。
 * 初始化成功后，使用 small_gicp 以上一帧位姿为初值持续跟踪 map -> odom。
 * 当 GICP 连续失败时，切回 KISSMatcher 做全局恢复，成功后继续 GICP 跟踪。
 *
 * 输入:
 * 订阅当前累计点云: /registered_scan
 * 订阅人工初始位姿: /initialpose
 *
 * 输出:
 * 发布 map -> odom 定位结果及有效性。TF 由独立广播节点发布。
 */

#include "global_kiss_matcher_relocalization/global_kiss_matcher_relocalization.hpp"

#include <algorithm>

namespace global_kiss_matcher_relocalization
{

GlobalKissMatcherRelocalizationNode::GlobalKissMatcherRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("kiss_matcher_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity()),
  reloc_state_(RelocState::KISS_GLOBAL_INIT)
{
  this->declareParameters();
  if (!use_global_initialization_) {
    reloc_state_ = RelocState::WAITING_FOR_INITIAL_POSE;
  }

  const auto lc_config = this->createLoopClosureConfig();
  reg_module_ = std::make_shared<kiss_matcher::LoopClosure>(lc_config, this->get_logger());

  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }

  previous_result_t_ = result_t_;

  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  loadGlobalMap(prior_pcd_file_);

  pcl::VoxelGrid<pcl::PointXYZ> kiss_voxel_grid;
  kiss_voxel_grid.setLeafSize(voxel_resolution_, voxel_resolution_, voxel_resolution_);
  pcl::PointCloud<pcl::PointXYZ>::Ptr kiss_target_xyz(
    new pcl::PointCloud<pcl::PointXYZ>());
  kiss_voxel_grid.setInputCloud(global_map_);
  kiss_voxel_grid.filter(*kiss_target_xyz);
  kiss_target_ = std::make_shared<pcl::PointCloud<PointType>>();
  kiss_target_->reserve(kiss_target_xyz->size());
  for (const auto & point : *kiss_target_xyz) {
    kiss_target_->push_back({point.x, point.y, point.z, 0.f});
  }
  RCLCPP_INFO(
    this->get_logger(), "Cached KISS target with %zu points", kiss_target_->size());

  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  coarse_target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, coarse_leaf_size_);
  small_gicp::estimate_covariances_omp(*coarse_target_, num_neighbors_, num_threads_);
  coarse_target_tree_ =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    coarse_target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  medium_target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, medium_leaf_size_);
  small_gicp::estimate_covariances_omp(*medium_target_, num_neighbors_, num_threads_);
  medium_target_tree_ =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    medium_target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  RCLCPP_INFO(
    this->get_logger(), "Cached GICP maps: coarse=%zu, medium=%zu, fine=%zu points",
    coarse_target_->size(), medium_target_->size(), target_->size());

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&GlobalKissMatcherRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&GlobalKissMatcherRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  const auto result_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  result_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
    "/localization/map_to_odom", result_qos);
  valid_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "/localization/valid", result_qos);
  global_relocalization_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/localization/trigger_global_relocalization",
    std::bind(
      &GlobalKissMatcherRelocalizationNode::triggerGlobalRelocalization, this,
      std::placeholders::_1, std::placeholders::_2));
  publishValidity(false);

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(std::min(
      {global_initialization_period_ms_, tracking_period_ms_, recovery_period_ms_})),
    std::bind(&GlobalKissMatcherRelocalizationNode::performRegistration, this));

}

void GlobalKissMatcherRelocalizationNode::declareParameters()
{
  global_leaf_size_ = this->declare_parameter<double>("global_leaf_size", 0.25);
  registered_leaf_size_ = this->declare_parameter<double>("registered_leaf_size", 0.25);
  coarse_leaf_size_ = this->declare_parameter<double>("coarse_leaf_size", 0.8);
  medium_leaf_size_ = this->declare_parameter<double>("medium_leaf_size", 0.5);
  fine_leaf_size_ = this->declare_parameter<double>("fine_leaf_size", 0.25);

  num_threads_ = this->declare_parameter<int>("num_threads", 4);
  num_neighbors_ = this->declare_parameter<int>("num_neighbors", 20);
  max_dist_sq_ = this->declare_parameter<double>("max_dist_sq", 1.0);
  voxel_resolution_ = this->declare_parameter<double>("voxel_resolution", 0.25);
  accumulation_window_size_ = this->declare_parameter<int>("accumulation_window_size", 10);
  const auto max_accumulated_points =
    this->declare_parameter<int64_t>("max_accumulated_points", 150000);
  max_accumulated_points_ = static_cast<size_t>(std::max<int64_t>(1, max_accumulated_points));
  global_initialization_period_ms_ =
    this->declare_parameter<int>("global_initialization_period_ms", 1000);
  tracking_period_ms_ = this->declare_parameter<int>("tracking_period_ms", 500);
  recovery_period_ms_ = this->declare_parameter<int>("recovery_period_ms", 2000);
  initial_confirmation_count_ = this->declare_parameter<int>("initial_confirmation_count", 2);
  initial_confirmation_min_new_scans_ =
    this->declare_parameter<int>("initial_confirmation_min_new_scans", 5);
  initial_confirmation_translation_delta_ =
    this->declare_parameter<double>("initial_confirmation_translation_delta", 0.3);
  initial_confirmation_rotation_delta_ =
    this->declare_parameter<double>("initial_confirmation_rotation_delta", 0.1745);
  initial_result_max_translation_delta_ =
    this->declare_parameter<double>("initial_result_max_translation_delta", 2.0);
  initial_result_max_rotation_delta_ =
    this->declare_parameter<double>("initial_result_max_rotation_delta", 0.7);
  max_result_translation_delta_ =
    this->declare_parameter<double>("max_result_translation_delta", 2.0);
  max_result_rotation_delta_ =
    this->declare_parameter<double>("max_result_rotation_delta", 0.8);
  recovery_confirmation_count_ =
    this->declare_parameter<int>("recovery_confirmation_count", 3);
  recovery_confirmation_min_new_scans_ =
    this->declare_parameter<int>("recovery_confirmation_min_new_scans", 5);
  recovery_confirmation_translation_delta_ =
    this->declare_parameter<double>("recovery_confirmation_translation_delta", 0.25);
  recovery_confirmation_rotation_delta_ =
    this->declare_parameter<double>("recovery_confirmation_rotation_delta", 0.0872665);
  if (accumulation_window_size_ < 1) {
    RCLCPP_WARN(this->get_logger(), "accumulation_window_size must be positive; using 1");
    accumulation_window_size_ = 1;
  }
  global_initialization_period_ms_ = std::max(1, global_initialization_period_ms_);
  tracking_period_ms_ = std::max(1, tracking_period_ms_);
  recovery_period_ms_ = std::max(1, recovery_period_ms_);
  initial_confirmation_count_ = std::max(1, initial_confirmation_count_);
  initial_confirmation_min_new_scans_ = std::max(1, initial_confirmation_min_new_scans_);
  recovery_confirmation_count_ = std::max(1, recovery_confirmation_count_);
  recovery_confirmation_min_new_scans_ = std::max(1, recovery_confirmation_min_new_scans_);

  map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = this->declare_parameter<std::string>("base_frame", "");
  robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "");
  lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "");
  prior_pcd_file_ = this->declare_parameter<std::string>("prior_pcd_file", "");
  input_cloud_topic_ = this->declare_parameter<std::string>("input_cloud_topic", "registered_scan");

  init_pose_ = this->declare_parameter<std::vector<double>>(
    "init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});

  // 是否使用 KISS 全局初始化
  use_global_initialization_ =
    this->declare_parameter<bool>("use_global_initialization", true);
  use_kiss_recovery_ = 
    this->declare_parameter<bool>("use_kiss_recovery", true);
  verify_kiss_with_gicp_ = 
    this->declare_parameter<bool>("verify_kiss_with_gicp", true);
  gicp_max_iterations_ =
    this->declare_parameter<int>("gicp_max_iterations", 20);
  gicp_translation_epsilon_ =
    this->declare_parameter<double>("gicp_translation_epsilon", 0.01);
  gicp_rotation_epsilon_ =
    this->declare_parameter<double>("gicp_rotation_epsilon", 0.00872665);
  gicp_min_inlier_ratio_ =
    this->declare_parameter<double>("gicp_min_inlier_ratio", 0.7);
  gicp_max_error_per_inlier_ =
    this->declare_parameter<double>("gicp_max_error_per_inlier", 1.0);
  coarse_max_dist_sq_ = this->declare_parameter<double>("coarse_max_dist_sq", 9.0);
  medium_max_dist_sq_ = this->declare_parameter<double>("medium_max_dist_sq", 2.25);
  coarse_gicp_min_inlier_ratio_ =
    this->declare_parameter<double>("coarse_gicp_min_inlier_ratio", 0.2);
  medium_gicp_min_inlier_ratio_ =
    this->declare_parameter<double>("medium_gicp_min_inlier_ratio", 0.45);
  gicp_min_consecutive_successes_ =
    this->declare_parameter<int>("gicp_min_consecutive_successes", 3);
  gicp_max_consecutive_failures_ =
    this->declare_parameter<int>("gicp_max_consecutive_failures", 8);
  recovery_min_points_ = 
    this->declare_parameter<int>("recovery_min_points", 1000);
  recovery_cooldown_sec_ = 
    this->declare_parameter<double>("recovery_cooldown_sec", 2.0);
  gicp_max_iterations_ = std::max(1, gicp_max_iterations_);
  gicp_translation_epsilon_ = std::max(1e-6, gicp_translation_epsilon_);
  gicp_rotation_epsilon_ = std::max(1e-6, gicp_rotation_epsilon_);
  gicp_min_inlier_ratio_ = std::clamp(gicp_min_inlier_ratio_, 0.0, 1.0);
  coarse_gicp_min_inlier_ratio_ = std::clamp(coarse_gicp_min_inlier_ratio_, 0.0, 1.0);
  medium_gicp_min_inlier_ratio_ = std::clamp(medium_gicp_min_inlier_ratio_, 0.0, 1.0);
  gicp_min_consecutive_successes_ = std::max(1, gicp_min_consecutive_successes_);
  gicp_max_consecutive_failures_ = std::max(1, gicp_max_consecutive_failures_);
}

kiss_matcher::LoopClosureConfig GlobalKissMatcherRelocalizationNode::createLoopClosureConfig()
{
  kiss_matcher::LoopClosureConfig lc_config;
  auto & gc = lc_config.gicp_config_;

  lc_config.voxel_res_ = voxel_resolution_;
  lc_config.verbose_ = this->declare_parameter<bool>("loop.verbose", true);
  lc_config.enable_global_registration_ =
    this->declare_parameter<bool>("enable_global_registration", true);
  lc_config.use_quatro_ = this->declare_parameter<bool>("loop.use_quatro", true);
  lc_config.num_inliers_threshold_ =
    this->declare_parameter<int>("loop.num_inliers_threshold", 3);  // 测试中

  gc.num_threads_ = num_threads_;
  gc.correspondence_randomness_ =
    this->declare_parameter<int>("loop.correspondence_randomness", 20);
  gc.max_num_iter_ = 
    this->declare_parameter<int>("loop.max_num_iter", 32);
  gc.scale_factor_for_corr_dist_ =
    this->declare_parameter<double>("loop.scale_factor_for_corr_dist", 5.0);
  gc.overlap_threshold_ = 
    this->declare_parameter<double>("loop.overlap_threshold", 80.0);

  return lc_config;
}

void GlobalKissMatcherRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  Eigen::Affine3d odom_to_lidar_odom;
  while (true) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

void GlobalKissMatcherRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);

  std::lock_guard<std::mutex> lock(cloud_mutex_);
  current_scan_frame_id_ = msg->header.frame_id;
  ++scan_sequence_;
  accumulated_point_count_ += scan->size();
  scan_window_.push_back(std::move(scan));
  while (scan_window_.size() > static_cast<size_t>(accumulation_window_size_) ||
    accumulated_point_count_ > max_accumulated_points_)
  {
    accumulated_point_count_ -= scan_window_.front()->size();
    scan_window_.pop_front();
  }
}

void GlobalKissMatcherRelocalizationNode::performRegistration()
{
  if (registration_busy_.exchange(true)) {
    return;
  }
  struct BusyReset
  {
    std::atomic_bool & busy;
    ~BusyReset() {busy.store(false);}
  } busy_reset{registration_busy_};

  RelocState rate_state;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    rate_state = reloc_state_;
  }
  int period_ms = tracking_period_ms_;
  if (rate_state == RelocState::KISS_GLOBAL_INIT) {
    period_ms = global_initialization_period_ms_;
  } else if (rate_state == RelocState::GLOBAL_RECOVERY) {
    period_ms = recovery_period_ms_;
  }
  const auto steady_now = std::chrono::steady_clock::now();
  if (last_registration_attempt_.time_since_epoch().count() != 0 &&
    steady_now - last_registration_attempt_ < std::chrono::milliseconds(period_ms))
  {
    return;
  }
  last_registration_attempt_ = steady_now;

  std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> scan_snapshot;
  uint64_t scan_sequence;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    scan_snapshot.assign(scan_window_.begin(), scan_window_.end());
    scan_sequence = scan_sequence_;
  }
  auto source_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (const auto & scan : scan_snapshot) {
    *source_cloud += *scan;
  }
  if (source_cloud->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  RelocState state;
  Eigen::Isometry3d previous;
  bool had_valid_pose;
  int previous_success_count;
  uint64_t revision;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state = reloc_state_;
    previous = previous_result_t_;
    had_valid_pose = has_valid_pose_;
    previous_success_count = gicp_success_count_;
    revision = state_revision_;
  }

  switch (state) {
    case RelocState::WAITING_FOR_INITIAL_POSE: {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Waiting for an RViz /initialpose before starting localization");
      return;
    }

    case RelocState::KISS_GLOBAL_INIT: {
      if (!use_global_initialization_) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (revision != state_revision_) {
          return;
        }
        reloc_state_ = RelocState::WAITING_FOR_INITIAL_POSE;
        ++state_revision_;
        RCLCPP_INFO(
          this->get_logger(),
          "KISS global initialization disabled. Waiting for /initialpose.");
        return;
      }

      Eigen::Isometry3d kiss_pose = Eigen::Isometry3d::Identity();
      size_t inliers = 0;
      if (tryKissAlignment(source_cloud, kiss_pose, inliers)) {
        bool awaiting_confirmation = false;
        bool awaiting_new_scans = false;
        int confirmation_count = 0;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (revision != state_revision_) {
            return;
          }
          if (initial_confirmation_count_ > 1) {
            awaiting_new_scans = pending_initial_count_ > 0 &&
              scan_sequence < pending_initial_scan_sequence_ +
              static_cast<uint64_t>(initial_confirmation_min_new_scans_);
            if (!awaiting_new_scans) {
              bool consistent = false;
              if (pending_initial_count_ > 0) {
                const double translation_delta =
                  (kiss_pose.translation() - pending_initial_result_.translation()).norm();
                const Eigen::AngleAxisd rotation_delta(
                  pending_initial_result_.rotation().transpose() * kiss_pose.rotation());
                consistent = translation_delta <= initial_confirmation_translation_delta_ &&
                  std::abs(rotation_delta.angle()) <= initial_confirmation_rotation_delta_;
              }
              pending_initial_count_ = consistent ? pending_initial_count_ + 1 : 1;
              pending_initial_result_ = kiss_pose;
              pending_initial_scan_sequence_ = scan_sequence;
            } else {
              awaiting_confirmation = true;
            }
            confirmation_count = pending_initial_count_;
            awaiting_confirmation = awaiting_confirmation ||
              pending_initial_count_ < initial_confirmation_count_;
          }
          if (awaiting_confirmation) {
            // Keep collecting scans. Re-running against the same rolling cloud
            // is not an independent confirmation of a global hypothesis.
          } else {
            pending_initial_count_ = 0;
            pending_initial_scan_sequence_ = 0;
            result_t_ = previous_result_t_ = kiss_pose;
            // KISS supplies a global seed. Do not expose it as a valid localization
            // until GICP has independently confirmed it on consecutive cycles.
            initial_aligned_ = false;
            has_valid_pose_ = false;
            reloc_state_ = RelocState::GICP_TRACKING;
            gicp_fail_count_ = 0;
            gicp_success_count_ = 0;
            ++state_revision_;
          }
        }
        if (awaiting_confirmation) {
          if (awaiting_new_scans) {
            RCLCPP_INFO_THROTTLE(
              this->get_logger(), *this->get_clock(), 3000,
              "KISS initial confirmation waiting for %d new scans",
              initial_confirmation_min_new_scans_);
          } else {
            RCLCPP_INFO(
              this->get_logger(), "KISS initial pose confirmation %d/%d",
              confirmation_count, initial_confirmation_count_);
          }
          return;
        }
        RCLCPP_INFO(
          this->get_logger(),
          "KISSMatcher seed accepted. Inliers: %zu. Waiting for %d consecutive GICP successes.",
          inliers, gicp_min_consecutive_successes_);
      } else {
        RCLCPP_WARN(
          this->get_logger(),
          "KISSMatcher initialization failed. Inliers: %zu. Retrying next cycle...", inliers);
      }
      return;
    }

    case RelocState::GICP_TRACKING: {
      Eigen::Isometry3d gicp_pose = Eigen::Isometry3d::Identity();
      const bool converged = tryGicpAlignment(
        source_cloud, previous, gicp_pose, !had_valid_pose);
      const bool first_manual_refinement = !had_valid_pose && previous_success_count == 0;
      const bool consistent = converged && (first_manual_refinement ?
        isConsistentInitialResult(previous, gicp_pose) :
        isConsistentResult(previous, gicp_pose));
      if (converged && consistent) {
        bool localization_confirmed = false;
        bool should_publish = false;
        int success_count = 0;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (revision != state_revision_) {
            return;
          }
          result_t_ = previous_result_t_ = gicp_pose;
          reloc_state_ = RelocState::GICP_TRACKING;
          gicp_fail_count_ = 0;
          if (!initial_aligned_) {
            ++gicp_success_count_;
            success_count = gicp_success_count_;
            if (gicp_success_count_ >= gicp_min_consecutive_successes_) {
              initial_aligned_ = true;
              has_valid_pose_ = true;
              localization_confirmed = true;
              should_publish = true;
            }
          } else {
            gicp_success_count_ = gicp_min_consecutive_successes_;
            success_count = gicp_success_count_;
            should_publish = true;
          }
          ++state_revision_;
        }
        if (should_publish) {
          publishResult(gicp_pose);
          if (localization_confirmed) {
            RCLCPP_INFO(
              this->get_logger(), "Localization validated by %d consecutive GICP successes",
              success_count);
          }
        } else {
          RCLCPP_INFO(
            this->get_logger(), "GICP validation %d/%d",
            success_count, gicp_min_consecutive_successes_);
        }
        return;
      }

      bool became_invalid = false;
      bool entered_global_recovery = false;
      int fail_count;
      uint64_t invalid_revision = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (revision != state_revision_) {
          return;
        }
        gicp_success_count_ = 0;
        gicp_fail_count_ = std::min(
          gicp_fail_count_ + 1, gicp_max_consecutive_failures_);
        fail_count = gicp_fail_count_;
        if (gicp_fail_count_ >= gicp_max_consecutive_failures_) {
          const bool was_valid = initial_aligned_;
          initial_aligned_ = false;
          has_valid_pose_ = false;
          became_invalid = was_valid;
          if (use_kiss_recovery_) {
            reloc_state_ = RelocState::GLOBAL_RECOVERY;
            entered_global_recovery = true;
            pending_recovery_count_ = 0;
            pending_recovery_scan_sequence_ = 0;
            last_recovery_attempt_time_ =
              rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
          }
        }
        ++state_revision_;
        invalid_revision = state_revision_;
      }
      RCLCPP_WARN(
        this->get_logger(), "GICP result rejected. fail_count=%d/%d",
        fail_count, gicp_max_consecutive_failures_);

      if (entered_global_recovery) {
        // A kidnapped robot can leave scans from two unrelated locations in
        // the rolling source cloud. Start global recovery with fresh data.
        bool recovery_still_active = false;
        {
          std::lock_guard<std::mutex> cloud_lock(cloud_mutex_);
          std::lock_guard<std::mutex> state_lock(state_mutex_);
          recovery_still_active = invalid_revision == state_revision_ &&
            reloc_state_ == RelocState::GLOBAL_RECOVERY;
          if (recovery_still_active) {
            scan_window_.clear();
            accumulated_point_count_ = 0;
          }
        }
        if (recovery_still_active) {
          RCLCPP_WARN(this->get_logger(), "GICP lost. Switching to global recovery.");
        }
      }

      if (became_invalid) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (invalid_revision == state_revision_ && !initial_aligned_) {
          publishValidity(false);
        }
      }
      return;
    }

    case RelocState::GLOBAL_RECOVERY: {
      if (static_cast<int>(source_cloud->size()) < recovery_min_points_) {
        RCLCPP_WARN(
          this->get_logger(), "KISSMatcher recovery waiting for points: %zu/%d",
          source_cloud->size(), recovery_min_points_);
        return;
      }

      const auto now = this->now();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (revision != state_revision_) {
          return;
        }
        const bool cooldown_elapsed =
          last_recovery_attempt_time_.nanoseconds() == 0 ||
          (now - last_recovery_attempt_time_).seconds() >= recovery_cooldown_sec_;
        if (!cooldown_elapsed) {
          return;
        }
        last_recovery_attempt_time_ = now;
      }

      Eigen::Isometry3d kiss_pose = Eigen::Isometry3d::Identity();
      size_t inliers = 0;
      if (!tryKissAlignment(source_cloud, kiss_pose, inliers)) {
        RCLCPP_WARN(
          this->get_logger(),
          "KISSMatcher recovery failed. Inliers: %zu. Continue accumulating...", inliers);
        return;
      }

      Eigen::Isometry3d recovered_pose = kiss_pose;
      int verified_successes = 0;
      if (verify_kiss_with_gicp_) {
        if (!tryGicpAlignment(source_cloud, kiss_pose, recovered_pose, true)) {
          RCLCPP_WARN(
            this->get_logger(),
            "KISSMatcher recovery produced a pose, but GICP verification failed. Continue recovery.");
          return;
        }
        verified_successes = 1;
      }

      bool awaiting_confirmation = false;
      bool awaiting_new_scans = false;
      int confirmation_count = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (revision != state_revision_) {
          return;
        }
        awaiting_new_scans = pending_recovery_count_ > 0 &&
          scan_sequence < pending_recovery_scan_sequence_ +
          static_cast<uint64_t>(recovery_confirmation_min_new_scans_);
        if (!awaiting_new_scans) {
          bool consistent = false;
          if (pending_recovery_count_ > 0) {
            const double translation_delta =
              (recovered_pose.translation() - pending_recovery_result_.translation()).norm();
            const Eigen::AngleAxisd rotation_delta(
              pending_recovery_result_.rotation().transpose() * recovered_pose.rotation());
            consistent = translation_delta <= recovery_confirmation_translation_delta_ &&
              std::abs(rotation_delta.angle()) <= recovery_confirmation_rotation_delta_;
          }
          pending_recovery_count_ = consistent ? pending_recovery_count_ + 1 : 1;
          pending_recovery_result_ = recovered_pose;
          pending_recovery_scan_sequence_ = scan_sequence;
        }
        confirmation_count = pending_recovery_count_;
        awaiting_confirmation = awaiting_new_scans ||
          pending_recovery_count_ < recovery_confirmation_count_;
        if (!awaiting_confirmation) {
          result_t_ = previous_result_t_ = recovered_pose;
          gicp_success_count_ = gicp_min_consecutive_successes_;
          initial_aligned_ = true;
          has_valid_pose_ = true;
          reloc_state_ = RelocState::GICP_TRACKING;
          gicp_fail_count_ = 0;
          pending_recovery_count_ = 0;
          pending_recovery_scan_sequence_ = 0;
        }
        ++state_revision_;
      }
      if (awaiting_confirmation) {
        if (awaiting_new_scans) {
          RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 3000,
            "Global recovery waiting for %d new scans",
            recovery_confirmation_min_new_scans_);
        } else {
          RCLCPP_INFO(
            this->get_logger(),
            "Global recovery confirmation %d/%d (KISS inliers: %zu, GICP checks: %d)",
            confirmation_count, recovery_confirmation_count_, inliers, verified_successes);
        }
        return;
      }

      publishResult(recovered_pose);
      RCLCPP_INFO(
        this->get_logger(),
        "Global recovery validated by %d independent scan windows. KISS inliers: %zu",
        recovery_confirmation_count_, inliers);
      return;
    }
  }
}

bool GlobalKissMatcherRelocalizationNode::tryKissAlignment(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & source_cloud,
  Eigen::Isometry3d & pose_out,
  size_t & inliers_out)
{
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setLeafSize(voxel_resolution_, voxel_resolution_, voxel_resolution_);

  pcl::PointCloud<pcl::PointXYZ>::Ptr src_down(new pcl::PointCloud<pcl::PointXYZ>());
  vg.setInputCloud(source_cloud);
  vg.filter(*src_down);

  RCLCPP_INFO(
    this->get_logger(), "KISSMatcher alignment: src=%zu, tgt=%zu (downsampled from %zu, %zu)",
    src_down->size(), kiss_target_->size(), source_cloud->size(), global_map_->size());

  pcl::PointCloud<PointType>::Ptr src_i(new pcl::PointCloud<PointType>());
  src_i->reserve(src_down->size());

  for (const auto & p : *src_down) {
    src_i->push_back({p.x, p.y, p.z, 0.f});
  }
  const auto & reg_output = reg_module_->coarseToFineAlignment(*src_i, *kiss_target_);
  inliers_out = reg_output.num_final_inliers_;
  if (!reg_output.is_valid_) {
    return false;
  }

  pose_out = Eigen::Isometry3d::Identity();
  pose_out.linear() = reg_output.pose_.block<3, 3>(0, 0);
  pose_out.translation() = reg_output.pose_.block<3, 1>(0, 3);
  return true;
}

bool GlobalKissMatcherRelocalizationNode::tryGicpAlignment(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & source_cloud,
  const Eigen::Isometry3d & initial_guess,
  Eigen::Isometry3d & pose_out,
  bool use_multiresolution)
{
  using CovarianceCloud = pcl::PointCloud<pcl::PointCovariance>;
  using CovarianceTree = small_gicp::KdTree<CovarianceCloud>;

  auto align_stage = [this, &source_cloud](
    const char * stage_name, double leaf_size,
    const CovarianceCloud::Ptr & stage_target,
    const std::shared_ptr<CovarianceTree> & stage_target_tree,
    double max_dist_sq, double min_inlier_ratio, bool check_error,
    const Eigen::Isometry3d & guess, Eigen::Isometry3d & aligned_pose) -> bool
    {
      auto source = small_gicp::voxelgrid_sampling_omp<
        pcl::PointCloud<pcl::PointXYZ>, CovarianceCloud>(*source_cloud, leaf_size);
      if (!source || source->size() <= static_cast<size_t>(num_neighbors_)) {
        RCLCPP_WARN(
          this->get_logger(), "%s GICP source is too small after voxel filtering: %zu points",
          stage_name, source ? source->size() : 0UL);
        return false;
      }

      small_gicp::estimate_covariances_omp(*source, num_neighbors_, num_threads_);
      register_->reduction.num_threads = num_threads_;
      register_->rejector.max_dist_sq = max_dist_sq;
      register_->optimizer.max_iterations = gicp_max_iterations_;
      register_->criteria.translation_eps = gicp_translation_epsilon_;
      register_->criteria.rotation_eps = gicp_rotation_epsilon_;

      const auto result = register_->align(*stage_target, *source, *stage_target_tree, guess);
      const double inlier_ratio =
        static_cast<double>(result.num_inliers) / static_cast<double>(source->size());
      const double error_per_inlier = result.error /
        static_cast<double>(std::max<size_t>(1, result.num_inliers));
      const bool error_ok = !check_error || gicp_max_error_per_inlier_ <= 0.0 ||
        error_per_inlier <= gicp_max_error_per_inlier_;
      const bool quality_ok = inlier_ratio >= min_inlier_ratio && error_ok;
      if (!result.converged || !quality_ok) {
        RCLCPP_WARN(
          this->get_logger(),
          "%s GICP rejected: converged=%s, iterations=%zu/%d, inliers=%zu/%zu "
          "(%.1f%%, minimum %.1f%%), error/inlier=%.4f",
          stage_name, result.converged ? "true" : "false", result.iterations + 1,
          gicp_max_iterations_, result.num_inliers, source->size(), 100.0 * inlier_ratio,
          100.0 * min_inlier_ratio, error_per_inlier);
        return false;
      }

      aligned_pose = result.T_target_source;
      return true;
    };

  Eigen::Isometry3d stage_pose = initial_guess;
  if (use_multiresolution) {
    if (!align_stage(
        "coarse", coarse_leaf_size_, coarse_target_, coarse_target_tree_,
        coarse_max_dist_sq_, coarse_gicp_min_inlier_ratio_, false, stage_pose, stage_pose))
    {
      return false;
    }
    if (!align_stage(
        "medium", medium_leaf_size_, medium_target_, medium_target_tree_,
        medium_max_dist_sq_, medium_gicp_min_inlier_ratio_, false, stage_pose, stage_pose))
    {
      return false;
    }
  }

  const double final_leaf_size = use_multiresolution ? fine_leaf_size_ : registered_leaf_size_;
  return align_stage(
    "fine", final_leaf_size, target_, target_tree_, max_dist_sq_,
    gicp_min_inlier_ratio_, true, stage_pose, pose_out);
}

bool GlobalKissMatcherRelocalizationNode::isConsistentResult(
  const Eigen::Isometry3d & previous, const Eigen::Isometry3d & candidate) const
{
  const double translation_delta = (candidate.translation() - previous.translation()).norm();
  const Eigen::AngleAxisd rotation_delta(previous.rotation().transpose() * candidate.rotation());
  const bool translation_ok = max_result_translation_delta_ <= 0.0 ||
    translation_delta <= max_result_translation_delta_;
  const bool rotation_ok = max_result_rotation_delta_ <= 0.0 ||
    std::abs(rotation_delta.angle()) <= max_result_rotation_delta_;
  if (!translation_ok || !rotation_ok) {
    RCLCPP_WARN(
      this->get_logger(), "Rejected pose jump: translation=%.3f m, rotation=%.3f rad",
      translation_delta, std::abs(rotation_delta.angle()));
  }
  return translation_ok && rotation_ok;
}

bool GlobalKissMatcherRelocalizationNode::isConsistentInitialResult(
  const Eigen::Isometry3d & previous, const Eigen::Isometry3d & candidate) const
{
  const double translation_delta = (candidate.translation() - previous.translation()).norm();
  const Eigen::AngleAxisd rotation_delta(previous.rotation().transpose() * candidate.rotation());
  const double rotation_angle = std::abs(rotation_delta.angle());
  const bool translation_ok = initial_result_max_translation_delta_ <= 0.0 ||
    translation_delta <= initial_result_max_translation_delta_;
  const bool rotation_ok = initial_result_max_rotation_delta_ <= 0.0 ||
    rotation_angle <= initial_result_max_rotation_delta_;
  if (!translation_ok || !rotation_ok) {
    RCLCPP_WARN(
      this->get_logger(),
      "Rejected initial GICP correction: translation=%.3f m (limit %.3f), "
      "rotation=%.3f rad (limit %.3f)",
      translation_delta, initial_result_max_translation_delta_, rotation_angle,
      initial_result_max_rotation_delta_);
  }
  return translation_ok && rotation_ok;
}

void GlobalKissMatcherRelocalizationNode::publishResult(const Eigen::Isometry3d & result)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!initial_aligned_ || !result.matrix().isApprox(result_t_.matrix())) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = this->now();
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result.translation();
  const Eigen::Quaterniond rotation(result.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  result_pub_->publish(transform_stamped);
  publishValidity(true);
}

void GlobalKissMatcherRelocalizationNode::publishValidity(bool valid)
{
  std_msgs::msg::Bool msg;
  msg.data = valid;
  valid_pub_->publish(msg);
}

void GlobalKissMatcherRelocalizationNode::triggerGlobalRelocalization(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    scan_window_.clear();
    accumulated_point_count_ = 0;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    initial_aligned_ = false;
    has_valid_pose_ = false;
    reloc_state_ = RelocState::GLOBAL_RECOVERY;
    gicp_fail_count_ = 0;
    gicp_success_count_ = 0;
    pending_initial_count_ = 0;
    pending_initial_scan_sequence_ = 0;
    pending_recovery_count_ = 0;
    pending_recovery_scan_sequence_ = 0;
    last_recovery_attempt_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    ++state_revision_;
  }
  publishValidity(false);
  response->success = true;
  response->message =
    "Global relocalization started; navigation remains paused until validation succeeds";
  RCLCPP_WARN(
    this->get_logger(),
    "Explicit global relocalization requested. Cleared old scans and invalidated localization.");
}

void GlobalKissMatcherRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN(
      this->get_logger(),
      "Rejected /initialpose in frame '%s'; this node requires frame '%s'",
      msg->header.frame_id.c_str(), map_frame_.c_str());
    return;
  }

  Eigen::Quaterniond orientation(
    msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  if (orientation.norm() < 1e-6) {
    RCLCPP_WARN(this->get_logger(), "Rejected /initialpose with an invalid zero quaternion");
    return;
  }
  orientation.normalize();

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = orientation.toRotationMatrix();

  std::string scan_frame;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    scan_frame = current_scan_frame_id_;
  }
  if (scan_frame.empty()) {
    RCLCPP_WARN(this->get_logger(), "Cannot apply initial pose before receiving a scan");
    return;
  }

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, scan_frame, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      previous_result_t_ = result_t_ = map_to_odom;
      pending_initial_count_ = 0;
      pending_initial_scan_sequence_ = 0;
      pending_recovery_count_ = 0;
      pending_recovery_scan_sequence_ = 0;
      // A manually supplied pose is only a seed. Publishing it immediately made
      // Nav2 start on an unverified transform and then pause a second later.
      initial_aligned_ = false;
      has_valid_pose_ = false;
      reloc_state_ = RelocState::GICP_TRACKING;
      gicp_fail_count_ = 0;
      gicp_success_count_ = 0;
      ++state_revision_;
    }
    publishValidity(false);
    RCLCPP_INFO(
      this->get_logger(), "Initial pose accepted as a seed; waiting for %d GICP confirmations",
      gicp_min_consecutive_successes_);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), scan_frame.c_str(), ex.what());
  }
}

}  // namespace global_kiss_matcher_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(global_kiss_matcher_relocalization::GlobalKissMatcherRelocalizationNode)
