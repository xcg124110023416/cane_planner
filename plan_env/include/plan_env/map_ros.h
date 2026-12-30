#ifndef _MAP_ROS_H
#define _MAP_ROS_H

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>

#include <ros/ros.h>
#include <tf/transform_listener.h>

#include <cv_bridge/cv_bridge.h>
#include <Eigen/Eigen>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/MarkerArray.h>
#include <onboard_detector/dynamicDetector.h>


#include <memory>
#include <random>
#include <mutex>
#include <utility>
#include <vector>

using std::shared_ptr;
using std::normal_distribution;
using std::default_random_engine;

namespace fast_planner {
class SDFMap;

class MapROS {
public:
  MapROS();
  ~MapROS();
  void setMap(SDFMap* map);
  void setDetector(const std::shared_ptr<onboardDetector::dynamicDetector>& detector);
  void init(bool update_esdf = true, bool moving_cloud_window = false);

    // subscribe external dynamic obstacles (e.g., published by onboard_detector node)
    void dynamicBBoxesCallback(const visualization_msgs::MarkerArrayConstPtr& msg);

private:
  void depthPoseCallback(const sensor_msgs::ImageConstPtr& img,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  void cloudPoseCallback(const sensor_msgs::PointCloud2ConstPtr& msg,
                         const geometry_msgs::PoseStampedConstPtr& pose);
  void depthOdomCallback(const sensor_msgs::ImageConstPtr& img,
                         const nav_msgs::OdometryConstPtr& odom);  
  void cloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr& msg,
                          const nav_msgs::OdometryConstPtr& odom);  
  void localUpdateCallback(const ros::WallTimerEvent & /*event*/);
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> buildDynamicFreeRegions();

  void updateESDFCallback(const ros::WallTimerEvent& /*event*/);
  void inflateMapCallback(const ros::WallTimerEvent &);
  void visCallback(const ros::WallTimerEvent& /*event*/);
  void freeMapCallback(const ros::WallTimerEvent& /*event*/);

  void odomCallback(const nav_msgs::OdometryConstPtr& odom);
  void odomOverrideCallback(const nav_msgs::OdometryConstPtr& odom);
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& img);
  void simulationSceneCallback(const sensor_msgs::PointCloud2ConstPtr& scene);

  // publishmap
  void publishMapAll();
  void publishMapLocal();
  void publishESDF();
  void publishUpdateRange();
  void publishUnknown();
  void publishDepth();

  void proessDepthImage();

  SDFMap* map_;
  std::shared_ptr<onboardDetector::dynamicDetector> detector_;
  // subscribed dynamic obstacles (converted from MarkerArray)
  std::vector<onboardDetector::box3D> latest_obstacles_;
  std::mutex obstacles_mutex_;
  // may use ExactTime?
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, geometry_msgs::PoseStamped>
      SyncPolicyImagePose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImagePose>> SynchronizerImagePose;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2,
                                                          geometry_msgs::PoseStamped>
      SyncPolicyCloudPose;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudPose>> SynchronizerCloudPose;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, nav_msgs::Odometry>
      SyncPolicyImageOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyImageOdom>> synchronizedImageOdom;
  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry>
      SyncPolicyCloudOdom;
  typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>> synchronizedCloudOdom;


  ros::NodeHandle node_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud_sub_;
  shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pose_sub_;
  shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
  SynchronizerImagePose sync_image_pose_;
  SynchronizerCloudPose sync_cloud_pose_;
  synchronizedImageOdom sync_image_odom_;
  synchronizedCloudOdom sync_cloud_odom_;

  ros::Publisher map_local_pub_, map_local_inflate_pub_, esdf_pub_, map_all_pub_, unknown_pub_,
      update_range_pub_, depth_pub_;
  ros::Subscriber indep_depth_sub_, indep_odom_sub_, indep_pose_sub_, indep_cloud_sub_, odom_override_sub_;
    ros::Subscriber dynamic_bbox_sub_;
  ros::WallTimer esdf_timer_, vis_timer_, freeMapTimer_, local_update_timer_, inflateTimer_;

  // params, depth projection
  double cx_, cy_, fx_, fy_;
  double depth_filter_maxdist_, depth_filter_mindist_;
  int depth_filter_margin_;
  double k_depth_scaling_factor_;
  int skip_pixel_;
  std::string frame_id_;
  // msg publication
  double esdf_slice_height_;
  double visualization_truncate_height_, visualization_truncate_low_;
  bool show_esdf_time_, show_occ_time_;
  bool show_all_map_;

  // data
  // flags of map state
  // Preserve the input timestamp through the three independent map timers.
  ros::Time cloud_stamp_, fused_stamp_, inflated_stamp_;
  bool local_updated_, esdf_need_update_, map_inflate_, local_map_ready_;
  bool moving_cloud_window_ = false;
  bool simulation_scene_changed_ = false;
  sensor_msgs::PointCloud2ConstPtr simulation_scene_;
  // input
  Eigen::Vector3d camera_pos_;
  Eigen::Quaterniond camera_q_;
  std::string odom_override_topic_;
  bool has_odom_override_;
  Eigen::Vector3d odom_override_pos_;
  Eigen::Quaterniond odom_override_q_;
  ros::Time odom_override_stamp_;
  unique_ptr<cv::Mat> depth_image_;
  vector<Eigen::Vector3d> proj_points_;
  int proj_points_cnt;
  double fuse_time_, esdf_time_, max_fuse_time_, max_esdf_time_;
  int fuse_num_, esdf_num_;
  pcl::PointCloud<pcl::PointXYZ> point_cloud_;

  normal_distribution<double> rand_noise_;
  default_random_engine eng_;

  ros::Time map_start_time_;
  tf::TransformListener tf_listener_;

  friend SDFMap;

  bool has_odom_, has_cloud_;
  std::mutex map_mutex_; // 声明一把锁
};
}

#endif
