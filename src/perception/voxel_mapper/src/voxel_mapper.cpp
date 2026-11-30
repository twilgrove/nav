#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <limits>
#include <vector>
#include <fstream>
#include <memory>
#include <string>
#include <unordered_map>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace voxel_mapper {
namespace {

struct VoxelHash {
  std::size_t operator()(const Eigen::Vector3i& v) const {
    return static_cast<std::size_t>(v.x()) * 73856093u ^ static_cast<std::size_t>(v.y()) * 19349669u ^
           static_cast<std::size_t>(v.z()) * 83492791u;
  }
};

struct Voxel {
  Eigen::Vector3f mean;
  std::uint32_t count;
};

constexpr std::uint32_t MAX_COUNT = 1000;

std::string timestamp_name() {
  const std::time_t now = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
  return buf;
}

}  // namespace

class VoxelMapper : public rclcpp::Node {
 public:
  explicit VoxelMapper(const rclcpp::NodeOptions& options) : rclcpp::Node("voxel_mapper", options) {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    voxel_size_ = declare_parameter<double>("voxel_size", 0.05);
    min_range_ = declare_parameter<double>("min_range", 0.3);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.2);
    maps_dir_ = declare_parameter<std::string>("maps_dir", "/opt/nav/maps");
    map_name_ = declare_parameter<std::string>("map_name", "");
    if (map_name_.empty()) {
      map_name_ = timestamp_name();
    }
    save_on_exit_ = declare_parameter<bool>("save_on_exit", true);
    grid_resolution_ = declare_parameter<double>("grid_resolution", 0.05);
    grid_min_z_ = declare_parameter<double>("grid_min_z", -0.2);
    grid_max_z_ = declare_parameter<double>("grid_max_z", 2.0);
    const double publish_period = declare_parameter<double>("publish_period", 2.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("map3d", rclcpp::QoS(1).transient_local());
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "rko_lio/deskewed_scan");
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic, rclcpp::QoS(10), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { insert(*msg); });
    save_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/save", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = save(response->message);
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(publish_period), [this] { publish(); });
  }

  ~VoxelMapper() override {
    if (save_on_exit_ && !voxels_.empty()) {
      std::string message;
      save(message);
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    }
  }

 private:
  void insert(const sensor_msgs::msg::PointCloud2& scan) {
    Eigen::Isometry3f pose;
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, scan.header.frame_id, scan.header.stamp,
                                                  rclcpp::Duration::from_seconds(tf_timeout_));
      pose = tf2::transformToEigen(tf).cast<float>();
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "skip scan: %s", e.what());
      return;
    }
    const float min_sq = static_cast<float>(min_range_ * min_range_);
    const float max_sq = static_cast<float>(max_range_ * max_range_);
    const float inv = static_cast<float>(1.0 / voxel_size_);
    for (sensor_msgs::PointCloud2ConstIterator<float> x(scan, "x"), y(scan, "y"), z(scan, "z"); x != x.end();
         ++x, ++y, ++z) {
      const Eigen::Vector3f local(*x, *y, *z);
      const float sq = local.squaredNorm();
      if (!std::isfinite(sq) || sq < min_sq || sq > max_sq) {
        continue;
      }
      const Eigen::Vector3f p = pose * local;
      const Eigen::Vector3i key = (p * inv).array().floor().cast<int>();
      auto [it, inserted] = voxels_.try_emplace(key, Voxel{p, 1});
      if (!inserted && it->second.count < MAX_COUNT) {
        ++it->second.count;
        it->second.mean += (p - it->second.mean) / static_cast<float>(it->second.count);
      }
    }
    stamp_ = scan.header.stamp;
    dirty_ = true;
  }

  void publish() {
    if (!dirty_ || map_pub_->get_subscription_count() + map_pub_->get_intra_process_subscription_count() == 0) {
      return;
    }
    dirty_ = false;
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp_;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(voxels_.size());
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
    for (const auto& [key, voxel] : voxels_) {
      *x = voxel.mean.x();
      *y = voxel.mean.y();
      *z = voxel.mean.z();
      ++x, ++y, ++z;
    }
    map_pub_->publish(msg);
  }

  bool save(std::string& message) {
    const std::filesystem::path dir = std::filesystem::path(maps_dir_) / map_name_;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::filesystem::path file = dir / "points.pcd";
    std::ofstream out(file, std::ios::binary);
    if (!out) {
      message = "cannot write " + file.string();
      return false;
    }
    out << "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " << voxels_.size()
        << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << voxels_.size() << "\nDATA binary\n";
    for (const auto& [key, voxel] : voxels_) {
      out.write(reinterpret_cast<const char*>(voxel.mean.data()), 3 * sizeof(float));
    }
    if (!out) {
      message = "failed writing " + file.string();
      return false;
    }
    if (!save_grid(dir, message)) {
      return false;
    }
    message = "saved " + std::to_string(voxels_.size()) + " points and 2D grid to " + dir.string();
    return true;
  }

  bool save_grid(const std::filesystem::path& dir, std::string& message) {
    constexpr std::uint8_t OCCUPIED = 0;
    constexpr std::uint8_t FREE = 254;
    Eigen::Vector2f lo = Eigen::Vector2f::Constant(std::numeric_limits<float>::max());
    Eigen::Vector2f hi = Eigen::Vector2f::Constant(std::numeric_limits<float>::lowest());
    for (const auto& [key, voxel] : voxels_) {
      if (voxel.mean.z() >= grid_min_z_ && voxel.mean.z() <= grid_max_z_) {
        lo = lo.cwiseMin(voxel.mean.head<2>());
        hi = hi.cwiseMax(voxel.mean.head<2>());
      }
    }
    if (lo.x() > hi.x()) {
      message = "no points for 2D grid";
      return false;
    }
    const float res = static_cast<float>(grid_resolution_);
    const int width = static_cast<int>(std::floor((hi.x() - lo.x()) / res)) + 1;
    const int height = static_cast<int>(std::floor((hi.y() - lo.y()) / res)) + 1;
    std::vector<std::uint8_t> grid(static_cast<std::size_t>(width) * height, FREE);
    for (const auto& [key, voxel] : voxels_) {
      const float z = voxel.mean.z();
      if (z < grid_min_z_ || z > grid_max_z_) {
        continue;
      }
      const int col = static_cast<int>((voxel.mean.x() - lo.x()) / res);
      const int row = height - 1 - static_cast<int>((voxel.mean.y() - lo.y()) / res);
      grid[static_cast<std::size_t>(row) * width + col] = OCCUPIED;
    }
    const std::filesystem::path pgm = dir / "map2d.pgm";
    std::ofstream image(pgm, std::ios::binary);
    image << "P5\n" << width << ' ' << height << "\n255\n";
    image.write(reinterpret_cast<const char*>(grid.data()), static_cast<std::streamsize>(grid.size()));
    std::ofstream yaml(dir / "map2d.yaml");
    yaml << "image: map2d.pgm\nmode: trinary\nresolution: " << grid_resolution_ << "\norigin: [" << lo.x() << ", "
         << lo.y() << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
    if (!image || !yaml) {
      message = "failed writing 2D grid in " + dir.string();
      return false;
    }
    return true;
  }

  std::string map_frame_;
  double voxel_size_, min_range_, max_range_, tf_timeout_;
  std::string maps_dir_, map_name_;
  bool save_on_exit_;
  double grid_resolution_, grid_min_z_, grid_max_z_;
  std::unordered_map<Eigen::Vector3i, Voxel, VoxelHash> voxels_;
  builtin_interfaces::msg::Time stamp_;
  bool dirty_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace voxel_mapper

RCLCPP_COMPONENTS_REGISTER_NODE(voxel_mapper::VoxelMapper)
