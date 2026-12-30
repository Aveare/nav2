#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include <pcl/common/common.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>

class LidarFilterNode : public rclcpp::Node
{
public:
  LidarFilterNode() : Node("lidar_filter_node")
  {
    this->declare_parameter("input_topic", "/livox/lidar");
    this->declare_parameter("output_topic", "/livox/lidar_filtered");
    this->declare_parameter("ground_topic", "/livox/ground_cloud");
    this->declare_parameter("obstacle_topic", "/livox/obstacle_cloud");
    // 裁剪参数 (CropBox)
    this->declare_parameter("min_x", -0.340);
    this->declare_parameter("max_x", 0.340);
    this->declare_parameter("min_y", -0.340);
    this->declare_parameter("max_y", 0.340);
    this->declare_parameter("min_z", -0.12);
    this->declare_parameter("max_z", 0.48);
    this->declare_parameter("negative", true); // true = 挖掉中间车身
    // 精细降采样参数 (0.005 m，与局部 STVL 体素对齐)
    this->declare_parameter("enable_voxel_downsample", true);
    this->declare_parameter("leaf_size", 0.005);
    // 倾斜地面 RANSAC 分割参数 (抑制雷达轻微俯仰/横滚导致的空旷地面误标)
    this->declare_parameter("enable_ground_filter", true);
    this->declare_parameter("ground_sensor_inverted", true);
    this->declare_parameter("sensor_height", 0.474);
    this->declare_parameter("ground_distance_threshold", 0.048);
    this->declare_parameter("ground_max_tilt_deg", 10.0);
    this->declare_parameter("ground_min_inliers", 80);
    this->declare_parameter("ground_clearing_max_z", -10.0);
    // 孤立飞点/反光噪点滤波 (RadiusOutlierRemoval)
    this->declare_parameter("enable_radius_outlier_filter", true);
    this->declare_parameter("outlier_radius", 0.08);
    this->declare_parameter("outlier_min_neighbors", 4);

    std::string input_topic = this->get_parameter("input_topic").as_string();
    std::string output_topic = this->get_parameter("output_topic").as_string();
    std::string ground_topic = this->get_parameter("ground_topic").as_string();
    std::string obstacle_topic = this->get_parameter("obstacle_topic").as_string();

    RCLCPP_INFO(this->get_logger(), "Listening on: %s", input_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing filtered cloud to: %s", output_topic.c_str());

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, rclcpp::SensorDataQoS(),
      std::bind(&LidarFilterNode::cloud_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, 10);
    ground_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(ground_topic, 5);
    obstacle_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_topic, 5);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("crop_box_marker", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000), std::bind(&LidarFilterNode::publish_marker, this));
  }

private:
  using PointT = pcl::PointXYZI;
  using CloudT = pcl::PointCloud<PointT>;

  double to_base_z(double sensor_z, bool inverted, double sensor_height) const
  {
    return inverted ? (sensor_height - sensor_z) : (sensor_z + sensor_height);
  }

  void publish_marker()
  {
    double min_x = this->get_parameter("min_x").as_double();
    double max_x = this->get_parameter("max_x").as_double();
    double min_y = this->get_parameter("min_y").as_double();
    double max_y = this->get_parameter("max_y").as_double();
    double min_z = this->get_parameter("min_z").as_double();
    double max_z = this->get_parameter("max_z").as_double();

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = last_cloud_frame_;
    marker.header.stamp = this->now();
    marker.ns = "vehicle_body";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.position.x = (max_x + min_x) / 2.0;
    marker.pose.position.y = (max_y + min_y) / 2.0;
    marker.pose.position.z = (max_z + min_z) / 2.0;
    marker.pose.orientation.w = 1.0;

    marker.scale.x = max_x - min_x;
    marker.scale.y = max_y - min_y;
    marker.scale.z = max_z - min_z;

    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker.color.a = 0.4;

    marker_pub_->publish(marker);
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg->header.frame_id.empty()) {
      last_cloud_frame_ = msg->header.frame_id;
    }

    CloudT::Ptr cloud_in(new CloudT);
    pcl::fromROSMsg(*msg, *cloud_in);

    // 1. CropBox 去除车身自遮挡点云
    pcl::CropBox<PointT> crop;
    crop.setInputCloud(cloud_in);
    Eigen::Vector4f min_pt, max_pt;
    min_pt << static_cast<float>(this->get_parameter("min_x").as_double()),
              static_cast<float>(this->get_parameter("min_y").as_double()),
              static_cast<float>(this->get_parameter("min_z").as_double()), 1.0f;
    max_pt << static_cast<float>(this->get_parameter("max_x").as_double()),
              static_cast<float>(this->get_parameter("max_y").as_double()),
              static_cast<float>(this->get_parameter("max_z").as_double()), 1.0f;
    crop.setMin(min_pt);
    crop.setMax(max_pt);
    crop.setNegative(this->get_parameter("negative").as_bool());

    CloudT::Ptr cloud_cropped(new CloudT);
    crop.filter(*cloud_cropped);

    // 2. 精细体素降采样 (默认 0.005 m)
    CloudT::Ptr cloud_work = cloud_cropped;
    if (this->get_parameter("enable_voxel_downsample").as_bool()) {
      float leaf = static_cast<float>(this->get_parameter("leaf_size").as_double());
      if (leaf > 0.0f && !cloud_work->empty()) {
        CloudT::Ptr cloud_ds(new CloudT);
        pcl::VoxelGrid<PointT> vg;
        vg.setInputCloud(cloud_work);
        vg.setLeafSize(leaf, leaf, leaf);
        vg.filter(*cloud_ds);
        cloud_work = cloud_ds;
      }
    }

    const bool enable_ground = this->get_parameter("enable_ground_filter").as_bool();
    const bool inverted = this->get_parameter("ground_sensor_inverted").as_bool();
    const double sensor_height = this->get_parameter("sensor_height").as_double();
    const double ground_thresh = this->get_parameter("ground_distance_threshold").as_double();
    constexpr double kPi = 3.14159265358979323846;
    const double max_tilt_rad =
      this->get_parameter("ground_max_tilt_deg").as_double() * kPi / 180.0;
    const int min_ground_inliers = this->get_parameter("ground_min_inliers").as_int();
    const double clearing_max_z = this->get_parameter("ground_clearing_max_z").as_double();

    CloudT::Ptr ground_cloud(new CloudT);
    CloudT::Ptr clearing_ground(new CloudT);
    CloudT::Ptr obstacle_candidates(new CloudT);

    // 3. 倾斜地面 RANSAC 拟合与分离
    bool plane_valid = false;
    double pa = 0.0, pb = 0.0, pc = 1.0, pd = 0.0;
    if (enable_ground && static_cast<int>(cloud_work->size()) >= min_ground_inliers) {
      CloudT::Ptr floor_band(new CloudT);
      floor_band->reserve(cloud_work->size());
      for (const auto & pt : cloud_work->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
          continue;
        }
        const double zb = to_base_z(pt.z, inverted, sensor_height);
        const double r2 = static_cast<double>(pt.x) * pt.x + static_cast<double>(pt.y) * pt.y;
        if (zb >= -0.30 && zb <= 0.18 && r2 >= 0.45 * 0.45) {
          floor_band->push_back(pt);
        }
      }

      if (static_cast<int>(floor_band->size()) >= min_ground_inliers) {
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::SACSegmentation<PointT> seg;
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
        seg.setEpsAngle(static_cast<float>(max_tilt_rad));
        seg.setMaxIterations(50);
        seg.setDistanceThreshold(ground_thresh);
        seg.setInputCloud(floor_band);
        seg.segment(*inliers, *coeffs);

        if (static_cast<int>(inliers->indices.size()) >= min_ground_inliers &&
          coeffs->values.size() == 4)
        {
          pa = coeffs->values[0];
          pb = coeffs->values[1];
          pc = coeffs->values[2];
          pd = coeffs->values[3];
          const double nnorm = std::sqrt(pa * pa + pb * pb + pc * pc);
          if (nnorm > 1e-6) {
            pa /= nnorm;
            pb /= nnorm;
            pc /= nnorm;
            pd /= nnorm;
            // 统一法向量指向“垂直向上”(base_link +Z): 倒装时对应 sensor -Z
            const double up_sign = inverted ? -1.0 : 1.0;
            if (pc * up_sign < 0.0) {
              pa = -pa;
              pb = -pb;
              pc = -pc;
              pd = -pd;
            }
            if (std::abs(pc) >= std::cos(max_tilt_rad)) {
              const double sensor_z_origin = -pd / pc;
              const double base_z_origin = to_base_z(sensor_z_origin, inverted, sensor_height);
              if (std::abs(base_z_origin) <= 0.25) {
                plane_valid = true;
              }
            }
          }
        }
      }
    }

    for (const auto & pt : cloud_work->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const double zb = to_base_z(pt.z, inverted, sensor_height);
      if (plane_valid) {
        const double signed_h = pa * pt.x + pb * pt.y + pc * pt.z + pd;
        if (signed_h <= ground_thresh) {
          if (std::abs(signed_h) <= ground_thresh) {
            ground_cloud->push_back(pt);
          }
          // 保留低于 -0.005 m 的地面点用于 STVL 向下射线清除，剔除翘起地面误报
          if (zb < clearing_max_z) {
            clearing_ground->push_back(pt);
          }
          continue;
        }
      }
      obstacle_candidates->push_back(pt);
    }

    // 4. 孤立飞点/反光噪点滤波 (仅过滤障碍物带，保留低处清除射线)
    CloudT::Ptr obstacle_clean = obstacle_candidates;
    if (this->get_parameter("enable_radius_outlier_filter").as_bool() &&
      !obstacle_candidates->empty())
    {
      const double radius = this->get_parameter("outlier_radius").as_double();
      const int min_neighbors = this->get_parameter("outlier_min_neighbors").as_int();
      if (radius > 0.0 && min_neighbors > 1) {
        CloudT::Ptr denoised(new CloudT);
        pcl::RadiusOutlierRemoval<PointT> ror;
        ror.setInputCloud(obstacle_candidates);
        ror.setRadiusSearch(radius);
        // PCL excludes the query point itself, so min_neighbors - 1 equals total neighborhood size min_neighbors.
        ror.setMinNeighborsInRadius(min_neighbors - 1);
        ror.filter(*denoised);
        obstacle_clean = denoised;
      }
    }

    CloudT::Ptr cloud_out(new CloudT);
    cloud_out->reserve(obstacle_clean->size() + clearing_ground->size());
    *cloud_out += *obstacle_clean;
    *cloud_out += *clearing_ground;

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*cloud_out, output);
    output.header = msg->header;
    pub_->publish(output);

    if (ground_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 ground_msg;
      pcl::toROSMsg(*ground_cloud, ground_msg);
      ground_msg.header = msg->header;
      ground_pub_->publish(ground_msg);
    }
    if (obstacle_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 obs_msg;
      pcl::toROSMsg(*obstacle_clean, obs_msg);
      obs_msg.header = msg->header;
      obstacle_pub_->publish(obs_msg);
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string last_cloud_frame_{"livox_frame"};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarFilterNode>());
  rclcpp::shutdown();
  return 0;
}