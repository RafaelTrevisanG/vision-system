#include <chrono>
#include <memory>
#include <vector>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "hera_msgs/srv/detect.hpp"
#include "hera_msgs/srv/get_detections.hpp"
#include "hera_msgs/msg/detection_with_mask.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/common.h>

using namespace std::chrono_literals;

class ImageProcesser : public rclcpp::Node
{
public:
  ImageProcesser() : Node("image_processer")
  {
    sub_node_ = std::make_shared<rclcpp::Node>("image_processer_client");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

    detections_service_ = this->create_service<hera_msgs::srv::GetDetections>(
      "get_detections",
      std::bind(&ImageProcesser::handle_get_detections, this, std::placeholders::_1, std::placeholders::_2)
    );

    detections_client_ = sub_node_->create_client<hera_msgs::srv::Detect>("detect_objects");

    pointcloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "camera/camera/depth/color/points",
      10,
      std::bind(&ImageProcesser::pointcloud_callback, this, std::placeholders::_1)
    );

    // Publisher para os clusters detectados
    cluster_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("detected_clusters", 10);

    info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera/camera/aligned_depth_to_color/camera_info",
      10,
      std::bind(&ImageProcesser::camera_info_callback, this, std::placeholders::_1)
    );

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    RCLCPP_INFO(this->get_logger(), "ImageProcesser pronto e aguardando CameraInfo...");
  }

private:
  rclcpp::Service<hera_msgs::srv::GetDetections>::SharedPtr detections_service_;
  rclcpp::Client<hera_msgs::srv::Detect>::SharedPtr detections_client_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_publisher_;
  std::vector<hera_msgs::msg::Detection> current_detections_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Node::SharedPtr sub_node_;

  sensor_msgs::msg::PointCloud2::SharedPtr last_cloud_;
  bool intrinsics_received_ = false;
  double fx_, fy_, cx_, cy_;

  void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (!intrinsics_received_) {
      fx_ = msg->k[0];
      cx_ = msg->k[2];
      fy_ = msg->k[4];
      cy_ = msg->k[5];
      intrinsics_received_ = true;
      RCLCPP_INFO(this->get_logger(), "Intrínsecos recebidos.");
    }
  }

  void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    last_cloud_ = msg;
  }
  
  void handle_get_detections(
  const std::shared_ptr<hera_msgs::srv::GetDetections::Request> request,
  std::shared_ptr<hera_msgs::srv::GetDetections::Response> response)
{
  if (!last_cloud_ || !intrinsics_received_) return;

  if (!detections_client_->wait_for_service(1s)) return;

  auto req = std::make_shared<hera_msgs::srv::Detect::Request>();
  req->model = request->model;

  auto future = detections_client_->async_send_request(req);

  if (rclcpp::spin_until_future_complete(sub_node_, future, 2s) 
      != rclcpp::FutureReturnCode::SUCCESS)
    return;

  auto yolo_resp = future.get();
  process_pcl(yolo_resp->detections.detections);

  // -------------------------
  // FILTRO SIMPLES
  // -------------------------

  std::vector<hera_msgs::msg::Detection> filtered_detections;

  std::string mode = request->mode;
  std::transform(mode.begin(), mode.end(), mode.begin(), ::tolower);

  // Converte lista alvo para lowercase
  std::vector<std::string> target_list;
  for (auto name : request->list)
  {
    std::transform(name.begin(), name.end(), name.begin(), ::tolower);
    target_list.push_back(name);
  }

  for (auto det : current_detections_)
  {
    std::string class_name = det.class_name;
    std::transform(class_name.begin(), class_name.end(), class_name.begin(), ::tolower);

    bool keep = true;

    if (mode == "whitelist")
    {
      if (std::find(target_list.begin(), target_list.end(), class_name) == target_list.end())
        keep = false;
    }
    else if (mode == "blacklist")
    {
      if (std::find(target_list.begin(), target_list.end(), class_name) != target_list.end())
        keep = false;
    }

    if (keep)
      filtered_detections.push_back(det);
  }

  response->detections = filtered_detections;
}


  void process_pcl(const std::vector<hera_msgs::msg::DetectionWithMask> & detections)
  {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*last_cloud_, *cloud);

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr combined_clusters(new pcl::PointCloud<pcl::PointXYZRGB>);

    for (const auto & det : detections)
    {
      const auto & bb = det.detection.bbox;
      double sum_x = 0, sum_y = 0, sum_z = 0;
      int count = 0;

      pcl::PointCloud<pcl::PointXYZRGB>::Ptr object_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

      for (const auto & point : cloud->points)
      {
        if (!std::isfinite(point.z) || point.z <= 0) continue;

        int u = std::round((point.x * fx_ / point.z) + cx_);
        int v = std::round((point.y * fy_ / point.z) + cy_);

        if (u >= bb.x1 && u < bb.x2 && v >= bb.y1 && v < bb.y2) {
          int mask_u = u - bb.x1;
          int mask_v = v - bb.y1;
          int mask_idx = mask_v * det.mask_width + mask_u;

          if (det.mask[mask_idx] != 0 && point.z > 0.3 && point.z < 2.5) {
            sum_x += point.x;
            sum_y += point.y;
            sum_z += point.z;
            count++;
            object_cloud->points.push_back(point);
          }
        }
      }

      if (count >= 30) {
        pcl::PointXYZRGB min_pt, max_pt;
        pcl::getMinMax3D(*object_cloud, min_pt, max_pt);

        double width = max_pt.x - min_pt.x;
        double height = max_pt.y - min_pt.y;
        double depth = max_pt.z - min_pt.z; 

        RCLCPP_INFO(this->get_logger(), "Objeto: %s | L: %.2fm | A: %.2fm", 
                    det.detection.class_name.c_str(), width, height);

        Eigen::Vector4f centroid;
        centroid << (sum_x / count), (sum_y / count), (sum_z / count), 1.0;
        publish_tf(det.detection.class_name + "_" + std::to_string(det.detection.track_id), centroid);
        
        hera_msgs::msg::Detection det_out = det.detection;

        det_out.pose.pose.position.x = centroid[0];
        det_out.pose.pose.position.y = centroid[1];
        det_out.pose.pose.position.z = centroid[2];
        det_out.pose.header.stamp = this->get_clock()->now();
        det_out.pose.header.frame_id = last_cloud_->header.frame_id;

        current_detections_.push_back(det_out);
        *combined_clusters += *object_cloud;
      }
    }

    // Publica a nuvem com todos os clusters encontrados
    if (!combined_clusters->empty()) {
      sensor_msgs::msg::PointCloud2 cluster_msg;
      pcl::toROSMsg(*combined_clusters, cluster_msg);
      cluster_msg.header = last_cloud_->header;
      cluster_publisher_->publish(cluster_msg);
    }
  }

  void publish_tf(const std::string & name, const Eigen::Vector4f & c)
  {

    geometry_msgs::msg::TransformStamped rotation_tf;

    try {
      rotation_tf = tf_buffer_->lookupTransform(
        "camera_depth_optical_frame",
        "camera_link",
        tf2::TimePointZero
      );
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
      return;
    }

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = last_cloud_->header.frame_id;
    t.child_frame_id = name;

    t.transform.translation.x = c[0];
    t.transform.translation.y = c[1];
    t.transform.translation.z = c[2];

    t.transform.rotation = rotation_tf.transform.rotation;

    tf_broadcaster_->sendTransform(t);
  }

};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageProcesser>());
  rclcpp::shutdown();
  return 0;
}