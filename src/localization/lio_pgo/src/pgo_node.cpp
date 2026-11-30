#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/vertex_se3.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace lio_pgo {
namespace {

class EdgeUp : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, g2o::VertexSE3> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void computeError() override {
    const auto* v = static_cast<const g2o::VertexSE3*>(_vertices[0]);
    _error = v->estimate().linear().transpose() * Eigen::Vector3d::UnitZ() - _measurement;
  }
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
};

double angle_of(const Eigen::Isometry3d& T) { return Eigen::AngleAxisd(T.linear()).angle(); }

Eigen::Isometry3d limit_step(const Eigen::Isometry3d& delta, double max_t, double max_r) {
  Eigen::Vector3d t = delta.translation();
  if (t.norm() > max_t) {
    t *= max_t / t.norm();
  }
  const Eigen::AngleAxisd aa(delta.linear());
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = Eigen::AngleAxisd(std::min(aa.angle(), max_r), aa.axis()).toRotationMatrix();
  out.translation() = t;
  return out;
}

Eigen::Matrix<double, 6, 6> information(double sigma_t, double sigma_r) {
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Zero();
  info.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() / (sigma_t * sigma_t);
  // g2o EdgeSE3 rotation error is the quaternion vector part, i.e. half the angle
  info.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * 4.0 / (sigma_r * sigma_r);
  return info;
}

int64_t to_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

}  // namespace

struct Keyframe {
  int64_t stamp_ns;
  Eigen::Isometry3d odom;
  Eigen::Isometry3d pose;
  double path;
  std::shared_ptr<const std::vector<Eigen::Vector3f>> points;
};

class PgoNode : public rclcpp::Node {
 public:
  explicit PgoNode(const rclcpp::NodeOptions& options) : rclcpp::Node("lio_pgo", options) {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    kf_translation_ = declare_parameter<double>("keyframe_translation", 1.0);
    kf_rotation_ = declare_parameter<double>("keyframe_rotation", 0.1745);
    kf_voxel_ = declare_parameter<double>("keyframe_voxel_size", 0.1);
    kf_accumulate_ = declare_parameter<int>("keyframe_accumulate", 10);
    odom_sigma_t_ = declare_parameter<double>("odom_sigma_t", 0.01);
    odom_sigma_t_per_m_ = declare_parameter<double>("odom_sigma_t_per_m", 0.01);
    odom_sigma_r_ = declare_parameter<double>("odom_sigma_r", 0.002);
    odom_sigma_r_per_m_ = declare_parameter<double>("odom_sigma_r_per_m", 0.001);
    gravity_sigma_ = declare_parameter<double>("gravity_sigma", 0.01);
    loop_radius_ = declare_parameter<double>("loop_search_radius", 5.0);
    loop_min_path_ = declare_parameter<double>("loop_min_path", 15.0);
    loop_min_interval_ = declare_parameter<int>("loop_min_interval", 3);
    loop_submap_half_ = declare_parameter<int>("loop_submap_half", 5);
    loop_max_corr_ = declare_parameter<double>("loop_max_correspondence", 1.0);
    loop_inlier_dist_ = declare_parameter<double>("loop_inlier_distance", 0.2);
    loop_min_overlap_ = declare_parameter<double>("loop_min_overlap", 0.5);
    loop_max_corr_t_ = declare_parameter<double>("loop_max_correction_t", 0.5);
    loop_max_corr_r_ = declare_parameter<double>("loop_max_correction_r", 0.0873);
    loop_sigma_t_ = declare_parameter<double>("loop_sigma_t", 0.02);
    loop_sigma_r_ = declare_parameter<double>("loop_sigma_r", 0.01);
    loop_robust_delta_ = declare_parameter<double>("loop_robust_delta", 2.0);
    optimize_iterations_ = declare_parameter<int>("optimize_iterations", 20);
    correction_speed_t_ = declare_parameter<double>("correction_speed_t", 0.05);
    correction_speed_r_ = declare_parameter<double>("correction_speed_r", 0.01);
    num_threads_ = declare_parameter<int>("num_threads", 2);
    const auto trajectory_file = declare_parameter<std::string>("trajectory_file", "");
    if (!trajectory_file.empty()) {
      trajectory_.open(trajectory_file);
      trajectory_ << std::fixed << std::setprecision(9);
    }

    using Block = g2o::BlockSolverX;
    auto linear = std::make_unique<g2o::LinearSolverEigen<Block::PoseMatrixType>>();
    optimizer_.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(std::make_unique<Block>(std::move(linear))));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("pgo/path", rclcpp::QoS(1).transient_local());
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "rko_lio/odom");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "rko_lio/deskewed_scan");
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::QoS(100),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odom_callback(msg); });
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic, rclcpp::QoS(10),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { scan_callback(msg); });
    worker_ = std::thread([this] { loop_worker(); });
  }

  ~PgoNode() override {
    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      stop_ = true;
    }
    worker_cv_.notify_all();
    worker_.join();
  }

 private:
  void scan_callback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    scans_.push_back(msg);
    while (scans_.size() > 10) {
      scans_.pop_front();
    }
    match();
  }

  void odom_callback(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    Eigen::Isometry3d odom;
    tf2::fromMsg(msg->pose.pose, odom);
    const int64_t stamp = to_ns(msg->header.stamp);
    odom_frame_ = msg->header.frame_id;
    base_frame_ = msg->child_frame_id;

    const double dt = last_odom_ns_ > 0 ? std::clamp((stamp - last_odom_ns_) * 1e-9, 0.0, 0.5) : 0.0;
    last_odom_ns_ = stamp;
    Eigen::Isometry3d target;
    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      target = target_correction_;
    }
    const Eigen::Isometry3d current = correction_ * odom;
    const Eigen::Isometry3d step =
        limit_step(current.inverse() * target * odom, correction_speed_t_ * dt, correction_speed_r_ * dt);
    correction_ = current * step * odom.inverse();

    geometry_msgs::msg::TransformStamped tf = tf2::eigenToTransform(correction_);
    tf.header.stamp = msg->header.stamp;
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = odom_frame_;
    tf_broadcaster_->sendTransform(tf);

    if (trajectory_.is_open()) {
      const Eigen::Isometry3d pose = correction_ * odom;
      const Eigen::Quaterniond q(pose.linear());
      trajectory_ << stamp * 1e-9 << ' ' << pose.translation().x() << ' ' << pose.translation().y() << ' '
                  << pose.translation().z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }

    odoms_.emplace_back(stamp, odom);
    while (odoms_.size() > 100) {
      odoms_.pop_front();
    }
    match();
  }

  void match() {
    while (!scans_.empty() && !odoms_.empty()) {
      const int64_t scan_stamp = to_ns(scans_.front()->header.stamp);
      const int64_t odom_stamp = odoms_.front().first;
      if (scan_stamp < odom_stamp) {
        scans_.pop_front();
      } else if (odom_stamp < scan_stamp) {
        odoms_.pop_front();
      } else {
        maybe_add_keyframe(*scans_.front(), odoms_.front().second, scan_stamp);
        scans_.pop_front();
        odoms_.pop_front();
      }
    }
  }

  void maybe_add_keyframe(const sensor_msgs::msg::PointCloud2& scan, const Eigen::Isometry3d& odom, int64_t stamp) {
    auto points = std::make_shared<std::vector<Eigen::Vector3f>>();
    points->reserve(scan.width * scan.height);
    for (sensor_msgs::PointCloud2ConstIterator<float> x(scan, "x"), y(scan, "y"), z(scan, "z"); x != x.end();
         ++x, ++y, ++z) {
      if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
        points->emplace_back(*x, *y, *z);
      }
    }
    recent_.emplace_back(odom, points);
    while (recent_.size() > static_cast<size_t>(kf_accumulate_)) {
      recent_.pop_front();
    }
    if (have_keyframe_) {
      const Eigen::Isometry3d delta = last_kf_odom_.inverse() * odom;
      if (delta.translation().norm() < kf_translation_ && angle_of(delta) < kf_rotation_) {
        return;
      }
    }
    std::vector<Eigen::Vector3f> merged;
    const Eigen::Isometry3d odom_inv = odom.inverse();
    for (const auto& [scan_odom, scan_points] : recent_) {
      const Eigen::Isometry3f T = (odom_inv * scan_odom).cast<float>();
      for (const auto& p : *scan_points) {
        merged.push_back(T * p);
      }
    }
    if (merged.size() < 100) {
      return;
    }
    const auto sampled = small_gicp::voxelgrid_sampling_omp(small_gicp::PointCloud(merged), kf_voxel_, num_threads_);
    auto kf_points = std::make_shared<std::vector<Eigen::Vector3f>>();
    kf_points->reserve(sampled->size());
    for (const auto& p : sampled->points) {
      kf_points->push_back(p.head<3>().cast<float>());
    }

    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      Keyframe kf{stamp, odom, odom, 0.0, kf_points};
      const int id = static_cast<int>(keyframes_.size());
      Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
      if (id > 0) {
        const Keyframe& last = keyframes_.back();
        delta = last.odom.inverse() * odom;
        kf.pose = last.pose * delta;
        kf.path = last.path + delta.translation().norm();
      }
      auto* vertex = new g2o::VertexSE3;
      vertex->setId(id);
      vertex->setEstimate(kf.pose);
      vertex->setFixed(id == 0);
      optimizer_.addVertex(vertex);
      if (id > 0) {
        const double dist = delta.translation().norm();
        auto* edge = new g2o::EdgeSE3;
        edge->setVertex(0, optimizer_.vertex(id - 1));
        edge->setVertex(1, vertex);
        edge->setMeasurement(delta);
        edge->setInformation(information(odom_sigma_t_ + odom_sigma_t_per_m_ * dist,
                                         odom_sigma_r_ + odom_sigma_r_per_m_ * dist));
        optimizer_.addEdge(edge);
        auto* up = new EdgeUp;
        up->setVertex(0, vertex);
        up->setMeasurement(odom.linear().transpose() * Eigen::Vector3d::UnitZ());
        up->setInformation(Eigen::Matrix3d::Identity() / (gravity_sigma_ * gravity_sigma_));
        optimizer_.addEdge(up);
      }
      keyframes_.push_back(kf);
    }
    have_keyframe_ = true;
    last_kf_odom_ = odom;
    publish_path();
    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      ++pending_;
    }
    worker_cv_.notify_one();
  }

  void loop_worker() {
    while (true) {
      {
        std::unique_lock<std::mutex> lock(worker_mutex_);
        worker_cv_.wait(lock, [this] { return stop_ || pending_ > 0; });
        if (stop_) {
          return;
        }
        pending_ = 0;
      }
      try_loop();
    }
  }

  void try_loop() {
    size_t k = 0;
    size_t j = 0;
    Eigen::Isometry3d init;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> source_points;
    std::vector<Eigen::Vector3d> target_points;
    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      if (keyframes_.size() < 2) {
        return;
      }
      k = keyframes_.size() - 1;
      if (last_loop_kf_ >= 0 && static_cast<int>(k) - last_loop_kf_ < loop_min_interval_) {
        return;
      }
      const Keyframe& current = keyframes_[k];
      double best = loop_radius_;
      bool found = false;
      for (size_t i = 0; i < k; ++i) {
        if (current.path - keyframes_[i].path < loop_min_path_) {
          break;
        }
        const double d = (keyframes_[i].pose.translation() - current.pose.translation()).norm();
        if (d < best) {
          best = d;
          j = i;
          found = true;
        }
      }
      if (!found) {
        return;
      }
      const Eigen::Isometry3d pose_j_inv = keyframes_[j].pose.inverse();
      init = pose_j_inv * current.pose;
      source_points = current.points;
      const size_t lo = j > static_cast<size_t>(loop_submap_half_) ? j - loop_submap_half_ : 0;
      const size_t hi = std::min(k - 1, j + loop_submap_half_);
      for (size_t i = lo; i <= hi; ++i) {
        if (current.path - keyframes_[i].path < loop_min_path_ / 2) {
          continue;
        }
        const Eigen::Isometry3d T = pose_j_inv * keyframes_[i].pose;
        for (const auto& p : *keyframes_[i].points) {
          target_points.push_back(T * p.cast<double>());
        }
      }
    }

    auto [target, tree] = small_gicp::preprocess_points(target_points, kf_voxel_, 10, num_threads_);
    const auto source = small_gicp::preprocess_points(*source_points, kf_voxel_, 10, num_threads_).first;
    small_gicp::RegistrationSetting setting;
    setting.type = small_gicp::RegistrationSetting::GICP;
    setting.num_threads = num_threads_;
    setting.max_iterations = 50;
    setting.max_correspondence_distance = loop_max_corr_;
    auto result = small_gicp::align(*target, *source, *tree, init, setting);
    setting.max_correspondence_distance = loop_inlier_dist_ * 1.5;
    result = small_gicp::align(*target, *source, *tree, result.T_target_source, setting);

    size_t inliers = 0;
    double sq_sum = 0.0;
    for (const auto& p : source->points) {
      size_t index;
      double sq;
      if (tree->nearest_neighbor_search(result.T_target_source * p, &index, &sq) &&
          sq < loop_inlier_dist_ * loop_inlier_dist_) {
        ++inliers;
        sq_sum += sq;
      }
    }
    const double overlap = static_cast<double>(inliers) / static_cast<double>(source->size());
    const double rmse = inliers > 0 ? std::sqrt(sq_sum / inliers) : 0.0;
    const Eigen::Isometry3d correction = init.inverse() * result.T_target_source;
    const bool accept = result.converged && overlap >= loop_min_overlap_ &&
                        correction.translation().norm() <= loop_max_corr_t_ && angle_of(correction) <= loop_max_corr_r_;
    RCLCPP_DEBUG(get_logger(), "loop %zu->%zu overlap %.2f rmse %.3f corr %.3f m %.2f deg %s", k, j, overlap, rmse,
                 correction.translation().norm(), angle_of(correction) * 180.0 / M_PI, accept ? "accepted" : "rejected");
    if (!accept) {
      return;
    }

    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      auto* edge = new g2o::EdgeSE3;
      edge->setVertex(0, optimizer_.vertex(static_cast<int>(j)));
      edge->setVertex(1, optimizer_.vertex(static_cast<int>(k)));
      edge->setMeasurement(result.T_target_source);
      edge->setInformation(information(loop_sigma_t_, loop_sigma_r_));
      auto* kernel = new g2o::RobustKernelCauchy;
      kernel->setDelta(loop_robust_delta_);
      edge->setRobustKernel(kernel);
      optimizer_.addEdge(edge);
      optimizer_.initializeOptimization();
      optimizer_.optimize(optimize_iterations_);
      for (size_t i = 0; i < keyframes_.size(); ++i) {
        keyframes_[i].pose = static_cast<g2o::VertexSE3*>(optimizer_.vertex(static_cast<int>(i)))->estimate();
      }
      const Keyframe& last = keyframes_.back();
      const Eigen::Isometry3d old_target = target_correction_;
      target_correction_ = last.pose * last.odom.inverse();
      last_loop_kf_ = static_cast<int>(k);
      ++loops_;
      const Eigen::Isometry3d shift = old_target.inverse() * target_correction_;
      RCLCPP_INFO(get_logger(),
                  "loop #%d %zu->%zu overlap %.2f rmse %.3f correction [%.3f %.3f %.3f] m %.2f deg, map->odom moves "
                  "%.3f m %.2f deg",
                  loops_, k, j, overlap, rmse, correction.translation().x(), correction.translation().y(),
                  correction.translation().z(), angle_of(correction) * 180.0 / M_PI, shift.translation().norm(),
                  angle_of(shift) * 180.0 / M_PI);
    }
    publish_path();
  }

  void publish_path() {
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      if (keyframes_.empty()) {
        return;
      }
      path.header.stamp = rclcpp::Time(keyframes_.back().stamp_ns);
      path.poses.reserve(keyframes_.size());
      for (const auto& kf : keyframes_) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = map_frame_;
        pose.header.stamp = rclcpp::Time(kf.stamp_ns);
        pose.pose = tf2::toMsg(kf.pose);
        path.poses.push_back(pose);
      }
    }
    path_pub_->publish(path);
  }

  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  double kf_translation_, kf_rotation_, kf_voxel_;
  int kf_accumulate_;
  double odom_sigma_t_, odom_sigma_t_per_m_, odom_sigma_r_, odom_sigma_r_per_m_, gravity_sigma_;
  double loop_radius_, loop_min_path_;
  int loop_min_interval_, loop_submap_half_;
  double loop_max_corr_, loop_inlier_dist_, loop_min_overlap_, loop_max_corr_t_, loop_max_corr_r_;
  double loop_sigma_t_, loop_sigma_r_, loop_robust_delta_;
  int optimize_iterations_;
  double correction_speed_t_, correction_speed_r_;
  int num_threads_;
  std::ofstream trajectory_;

  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> scans_;
  std::deque<std::pair<int64_t, Eigen::Isometry3d>> odoms_;
  std::deque<std::pair<Eigen::Isometry3d, std::shared_ptr<std::vector<Eigen::Vector3f>>>> recent_;
  bool have_keyframe_ = false;
  Eigen::Isometry3d last_kf_odom_ = Eigen::Isometry3d::Identity();
  int64_t last_odom_ns_ = 0;
  Eigen::Isometry3d correction_ = Eigen::Isometry3d::Identity();

  std::mutex graph_mutex_;
  g2o::SparseOptimizer optimizer_;
  std::deque<Keyframe> keyframes_;
  Eigen::Isometry3d target_correction_ = Eigen::Isometry3d::Identity();
  int last_loop_kf_ = -1;
  int loops_ = 0;

  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  int pending_ = 0;
  bool stop_ = false;
  std::thread worker_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
};

}  // namespace lio_pgo

RCLCPP_COMPONENTS_REGISTER_NODE(lio_pgo::PgoNode)
