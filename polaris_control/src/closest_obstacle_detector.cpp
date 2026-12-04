#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <Eigen/Dense>
#include <cstdint>
#include <deque>
#include <unordered_set>
#include <vector>
#include <cmath>

/*
Universidade Federal de Minas Gerais (UFMG) - 2025
Laboratório CORO
Instituto Tecnologico Vale (ITV)

Contact:
Enio Moreira Silva Júnior, <eniomoreirasilva@gmail.com>

Node: Closest Obstacle Detector
Description: Detector for 2D LaserScan data
             Converts scan to points, drops the robot's own footprint, drops
             veil (mixed-pixel) returns between an edge and the background,
             keeps only returns that persist across scans in the world frame
             (static surroundings), and clusters with DBSCAN (neighbourhood
             growing with range) to reject the remaining noise.
Input: sensor_msgs/msg/LaserScan
Output: geometry_msgs/msg/Point (closest obstacle point, world frame; legacy
        single-obstacle controller mode)
        sensor_msgs/msg/PointCloud2 (every clustered point within
        points_max_range, scan frame and stamp; published for every scan, empty
        when the surroundings are clear, so consumers can tell fresh from stale)
*/

using namespace std::chrono_literals;

class LaserScanObstacleDetector : public rclcpp::Node {
public:
    LaserScanObstacleDetector() : Node("laserscan_obstacle_detector") {
        loadParameters();
        setupROS();
        
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        RCLCPP_INFO(get_logger(), "LaserScan Obstacle Detector Node Started");
        RCLCPP_INFO(get_logger(), "  DBSCAN eps: %.3f m", eps_);
        RCLCPP_INFO(get_logger(), "  DBSCAN min_points: %d", min_points_);
        RCLCPP_INFO(get_logger(), "  Max range: %.2f m", max_range_);
        RCLCPP_INFO(get_logger(), "  Footprint filter: %s, shadow filter: %s (%.1f deg, %d beams), persistence: %d of %d scans @ %.2f m",
            footprint_max_x_ > footprint_min_x_ ? "on" : "off",
            shadow_filter_ ? "on" : "off", shadow_min_angle_ * 180.0 / M_PI, shadow_window_,
            persistence_min_hits_, persistence_scans_, persistence_cell_);
    }

private:
    // Parameters
    std::string input_topic_;
    std::string output_topic_;
    std::string visualization_topic_;
    std::string laser_frame_;
    std::string world_frame_;
    double eps_;                    // DBSCAN neighborhood radius (minimum)
    double eps_range_factor_;       // eps grows to factor * range * angle_increment
    int min_points_;                // DBSCAN minimum points per cluster
    std::string points_topic_;
    double points_max_range_;       // Range of the published point set
    // Robot footprint in the scan frame; returns inside it are the robot itself.
    double footprint_min_x_, footprint_max_x_, footprint_min_y_, footprint_max_y_;
    double max_range_;              // Maximum laser range to consider
    double min_range_;              // Minimum laser range to consider
    bool publish_markers_;
    // Veil filter: a return is dropped when the segment to a nearer neighbour
    // within shadow_window beams is within shadow_min_angle of its beam.
    bool shadow_filter_;
    double shadow_min_angle_;       // rad
    int shadow_window_;
    // Persistence filter: keep a return only if its world cell (or one next
    // to it) was also hit in persistence_min_hits - 1 of the previous
    // persistence_scans - 1 scans. persistence_scans <= 1 disables it.
    int persistence_scans_;
    int persistence_min_hits_;
    double persistence_cell_;
    std::string persistence_frame_;
    double persistence_min_keep_;   // below this kept fraction: frame jump, pass through
    std::deque<std::unordered_set<std::uint64_t>> history_;
    
    // ROS interfaces
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
    std::vector<double> point_eps_;
    
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

    void loadParameters() {
        input_topic_ = declare_parameter<std::string>("input_topic", "scan");
        output_topic_ = declare_parameter<std::string>("output_topic", "closest_obstacle");
        visualization_topic_ = declare_parameter<std::string>("visualization_topic", "obstacle_clusters");
        laser_frame_ = declare_parameter<std::string>("laser_frame", "base_scan");
        world_frame_ = declare_parameter<std::string>("world_frame", "odom");
        eps_ = declare_parameter<double>("eps", 0.3);
        eps_range_factor_ = declare_parameter<double>("eps_range_factor", 0.0);
        min_points_ = declare_parameter<int>("min_points", 3);
        points_topic_ = declare_parameter<std::string>("points_topic", "obstacle_points");
        points_max_range_ = declare_parameter<double>("points_max_range", 3.0);
        // Zero-size footprint (the default) disables the filter.
        footprint_min_x_ = declare_parameter<double>("footprint_min_x", 0.0);
        footprint_max_x_ = declare_parameter<double>("footprint_max_x", 0.0);
        footprint_min_y_ = declare_parameter<double>("footprint_min_y", 0.0);
        footprint_max_y_ = declare_parameter<double>("footprint_max_y", 0.0);
        max_range_ = declare_parameter<double>("max_range", 10.0);
        min_range_ = declare_parameter<double>("min_range", 0.1);
        publish_markers_ = declare_parameter<bool>("publish_markers", true);
        shadow_filter_ = declare_parameter<bool>("shadow_filter", false);
        shadow_min_angle_ = declare_parameter<double>("shadow_min_angle_deg", 10.0) * M_PI / 180.0;
        shadow_window_ = declare_parameter<int>("shadow_window", 2);
        persistence_scans_ = declare_parameter<int>("persistence_scans", 1);
        persistence_min_hits_ = declare_parameter<int>("persistence_min_hits", 2);
        persistence_cell_ = declare_parameter<double>("persistence_cell", 0.05);
        // Empty: world_frame. A smooth frame (odom) avoids dropouts when the
        // localization correction jumps.
        persistence_frame_ = declare_parameter<std::string>("persistence_frame", "");
        persistence_min_keep_ = declare_parameter<double>("persistence_min_keep", 0.3);
    }

    void setupROS() {
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            input_topic_, rclcpp::SensorDataQoS(), 
            std::bind(&LaserScanObstacleDetector::scanCallback, this, std::placeholders::_1));
        
        obstacle_pub_ = create_publisher<geometry_msgs::msg::Point>(output_topic_, 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(visualization_topic_, 10);
        points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(points_topic_, rclcpp::SensorDataQoS());
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Convert LaserScan to 2D points
        std::vector<Eigen::Vector2d> points;
        laserScanToPoints(msg, points);
        persistenceFilter(msg->header, points);

        // Perform DBSCAN clustering (empty input gives no clusters)
        std::vector<std::vector<Eigen::Vector2d>> clusters = dbscanClustering(points);

        // Every scan publishes the point set, even when clear: an empty set
        // tells the controller the surroundings are free, no message that the
        // detector or the scan is gone.
        publishObstaclePoints(clusters, msg->header);

        if (points.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No valid points in laser scan");
        }

        // Closest point of the closest cluster: the surface, not the centroid,
        // which for a wall can lie meters away from where the robot meets it.
        int closest_cluster_idx = -1;
        double min_distance = std::numeric_limits<double>::max();
        Eigen::Vector2d closest_point;

        for (size_t i = 0; i < clusters.size(); ++i) {
            for (const auto& p : clusters[i]) {
                const double dist = p.norm();
                if (dist < min_distance) {
                    min_distance = dist;
                    closest_cluster_idx = static_cast<int>(i);
                    closest_point = p;
                }
            }
        }

        // Transform to world frame and publish
        if (closest_cluster_idx >= 0) {
            geometry_msgs::msg::Point obstacle_world;
            if (transformToWorldFrame(closest_point, msg->header, obstacle_world)) {
                obstacle_pub_->publish(obstacle_world);

                RCLCPP_DEBUG(get_logger(), "Closest obstacle at (%.2f, %.2f) local, distance: %.2f m",
                    closest_point.x(), closest_point.y(), min_distance);
            }
        }

        // Publish visualization markers
        if (publish_markers_) {
            publishClusterMarkers(clusters, closest_cluster_idx, msg->header);
        }
    }

    void publishObstaclePoints(const std::vector<std::vector<Eigen::Vector2d>>& clusters,
                               const std_msgs::msg::Header& header) {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header = header;
        cloud.height = 1;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        size_t count = 0;
        for (const auto& cluster : clusters) {
            for (const auto& p : cluster) {
                count += p.norm() <= points_max_range_;
            }
        }
        modifier.resize(count);
        sensor_msgs::PointCloud2Iterator<float> it_x(cloud, "x"), it_y(cloud, "y"), it_z(cloud, "z");
        for (const auto& cluster : clusters) {
            for (const auto& p : cluster) {
                if (p.norm() > points_max_range_) {
                    continue;
                }
                *it_x = static_cast<float>(p.x());
                *it_y = static_cast<float>(p.y());
                *it_z = 0.0f;
                ++it_x; ++it_y; ++it_z;
            }
        }
        points_pub_->publish(cloud);
    }

    bool insideFootprint(double x, double y) const {
        return footprint_max_x_ > footprint_min_x_ && footprint_max_y_ > footprint_min_y_ &&
               x >= footprint_min_x_ && x <= footprint_max_x_ &&
               y >= footprint_min_y_ && y <= footprint_max_y_;
    }

    void laserScanToPoints(const sensor_msgs::msg::LaserScan::SharedPtr& scan,
                          std::vector<Eigen::Vector2d>& points) {
        point_eps_.clear();
        const double angle_step = std::abs(scan->angle_increment);
        const size_t n = scan->ranges.size();

        std::vector<char> valid(n, 0);
        for (size_t i = 0; i < n; ++i) {
            const float range = scan->ranges[i];
            valid[i] = std::isfinite(range) &&
                range >= min_range_ &&
                range <= max_range_ &&
                range >= scan->range_min &&
                range <= scan->range_max;
        }

        for (size_t i = 0; i < n; ++i) {
            if (!valid[i]) {
                continue;
            }
            const double range = scan->ranges[i];
            if (shadow_filter_ && isVeil(scan, valid, i)) {
                continue;
            }
            const double angle = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
            const double x = range * std::cos(angle);
            const double y = range * std::sin(angle);
            if (!insideFootprint(x, y)) {
                points.emplace_back(x, y);
                // Neighbouring beams spread apart with range; keep them linked.
                point_eps_.push_back(std::max(eps_, eps_range_factor_ * range * angle_step));
            }
        }
    }

    // Mixed-pixel returns at a depth edge lie almost along the beam, between
    // the foreground edge and the background. A return is a veil when the
    // segment to a nearer neighbouring return makes less than
    // shadow_min_angle with its own beam. The foreground edge itself has no
    // nearer neighbour on that side and is kept.
    bool isVeil(const sensor_msgs::msg::LaserScan::SharedPtr& scan,
                const std::vector<char>& valid, size_t i) const {
        const double r1 = scan->ranges[i];
        const double step = std::abs(scan->angle_increment);
        const int n = static_cast<int>(scan->ranges.size());
        for (int k = 1; k <= shadow_window_; ++k) {
            for (int j : {static_cast<int>(i) - k, static_cast<int>(i) + k}) {
                if (j < 0 || j >= n || !valid[j]) {
                    continue;
                }
                const double r2 = scan->ranges[j];
                if (r2 >= r1) {
                    continue;
                }
                const double included = k * step;
                // Angle at the far return between its beam (back toward the
                // sensor) and the segment to the nearer return.
                const double angle = std::atan2(r2 * std::sin(included), r1 - r2 * std::cos(included));
                if (std::abs(angle) < shadow_min_angle_) {
                    return true;
                }
            }
        }
        return false;
    }

    static std::uint64_t cellKey(std::int64_t ix, std::int64_t iy) {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) |
               static_cast<std::uint32_t>(iy);
    }

    // Static surroundings: a real surface is hit again scan after scan at the
    // same world position; veil, phantom and speckle returns are not. Without a
    // transform the scan passes unfiltered and the history restarts.
    void persistenceFilter(const std_msgs::msg::Header& header, std::vector<Eigen::Vector2d>& points) {
        if (persistence_scans_ <= 1 || persistence_min_hits_ <= 1 || persistence_cell_ <= 0.0) {
            return;
        }
        const std::string& frame = persistence_frame_.empty() ? world_frame_ : persistence_frame_;
        // Never wait: the odometry transform for the scan stamp often arrives
        // after the scan, and blocking here drops scans. The latest pose is
        // a few cm off at walking speed, inside the one-cell tolerance.
        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_buffer_->lookupTransform(frame, header.frame_id, header.stamp);
        } catch (tf2::TransformException&) {
            try {
                tf = tf_buffer_->lookupTransform(frame, header.frame_id, tf2::TimePointZero);
            } catch (tf2::TransformException& ex) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Persistence filter off for this scan (no %s <- %s): %s",
                    frame.c_str(), header.frame_id.c_str(), ex.what());
                history_.clear();
                return;
            }
        }
        const auto& q = tf.transform.rotation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double tx = tf.transform.translation.x, ty = tf.transform.translation.y;

        std::unordered_set<std::uint64_t> current;
        std::vector<std::pair<std::int64_t, std::int64_t>> cells(points.size());
        for (size_t i = 0; i < points.size(); ++i) {
            const double wx = tx + c * points[i].x() - s * points[i].y();
            const double wy = ty + s * points[i].x() + c * points[i].y();
            cells[i] = {static_cast<std::int64_t>(std::floor(wx / persistence_cell_)),
                        static_cast<std::int64_t>(std::floor(wy / persistence_cell_))};
            current.insert(cellKey(cells[i].first, cells[i].second));
        }

        // Too little history yet (start, or after a transform gap): pass through.
        if (static_cast<int>(history_.size()) >= persistence_min_hits_ - 1) {
            std::vector<Eigen::Vector2d> kept;
            std::vector<double> kept_eps;
            kept.reserve(points.size());
            for (size_t i = 0; i < points.size(); ++i) {
                int hits = 1;
                for (const auto& past : history_) {
                    bool seen = false;
                    for (int dx = -1; dx <= 1 && !seen; ++dx) {
                        for (int dy = -1; dy <= 1 && !seen; ++dy) {
                            seen = past.count(cellKey(cells[i].first + dx, cells[i].second + dy)) > 0;
                        }
                    }
                    hits += seen;
                }
                if (hits >= persistence_min_hits_) {
                    kept.push_back(points[i]);
                    if (i < point_eps_.size()) {
                        kept_eps.push_back(point_eps_[i]);
                    }
                }
            }
            // Static surroundings keep most returns. Losing most of them at
            // once means the frame jumped (relocalization), not that the
            // world emptied: pass this scan through and start over rather
            // than report the surroundings clear.
            if (points.size() >= 10 &&
                static_cast<double>(kept.size()) < persistence_min_keep_ * static_cast<double>(points.size())) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Persistence filter kept only %zu of %zu returns; assuming a %s jump and passing the scan through.",
                    kept.size(), points.size(), frame.c_str());
                history_.clear();
            } else {
                points.swap(kept);
                point_eps_.swap(kept_eps);
            }
        }

        history_.push_front(std::move(current));
        while (static_cast<int>(history_.size()) > persistence_scans_ - 1) {
            history_.pop_back();
        }
    }

    bool transformToWorldFrame(const Eigen::Vector2d& point_local,
                              const std_msgs::msg::Header& header,
                              geometry_msgs::msg::Point& point_world) {
        try {
            // Create point in laser frame
            geometry_msgs::msg::PointStamped point_laser;
            point_laser.header = header;
            point_laser.point.x = point_local.x();
            point_laser.point.y = point_local.y();
            point_laser.point.z = 0.0;

            // Transform to world frame
            auto point_transformed = tf_buffer_->transform(
                point_laser, world_frame_, tf2::durationFromSec(0.1));
            
            point_world = point_transformed.point;
            return true;
            
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Could not transform from %s to %s: %s", 
                header.frame_id.c_str(), world_frame_.c_str(), ex.what());
            return false;
        }
    }

    std::vector<std::vector<Eigen::Vector2d>> dbscanClustering(
        const std::vector<Eigen::Vector2d>& points) {
        
        std::vector<int> labels(points.size(), -1);  // -1 = unclassified
        int cluster_id = 0;

        for (size_t i = 0; i < points.size(); ++i) {
            if (labels[i] != -1) continue;

            std::vector<size_t> neighbors = regionQuery(points, i);

            if (static_cast<int>(neighbors.size()) < min_points_) {
                labels[i] = -2;  // Mark as noise
                continue;
            }

            labels[i] = cluster_id;
            expandCluster(points, labels, neighbors, cluster_id);
            cluster_id++;
        }

        // Group points by cluster
        std::vector<std::vector<Eigen::Vector2d>> clusters(cluster_id);
        for (size_t i = 0; i < points.size(); ++i) {
            if (labels[i] >= 0) {
                clusters[labels[i]].push_back(points[i]);
            }
        }

        RCLCPP_DEBUG(get_logger(), "DBSCAN found %d clusters from %zu points", 
            cluster_id, points.size());
        return clusters;
    }

    std::vector<size_t> regionQuery(const std::vector<Eigen::Vector2d>& points, size_t idx) {
        std::vector<size_t> neighbors;
        const auto& point = points[idx];

        const double eps = idx < point_eps_.size() ? point_eps_[idx] : eps_;
        for (size_t i = 0; i < points.size(); ++i) {
            if ((points[i] - point).norm() <= eps) {
                neighbors.push_back(i);
            }
        }

        return neighbors;
    }

    void expandCluster(const std::vector<Eigen::Vector2d>& points,
                      std::vector<int>& labels,
                      std::vector<size_t>& neighbors,
                      int cluster_id) {
        
        size_t i = 0;
        while (i < neighbors.size()) {
            size_t neighbor_idx = neighbors[i];

            if (labels[neighbor_idx] == -2) {
                labels[neighbor_idx] = cluster_id;
            }

            if (labels[neighbor_idx] != -1) {
                i++;
                continue;
            }

            labels[neighbor_idx] = cluster_id;

            std::vector<size_t> neighbor_neighbors = regionQuery(points, neighbor_idx);

            if (static_cast<int>(neighbor_neighbors.size()) >= min_points_) {
                neighbors.insert(neighbors.end(), 
                    neighbor_neighbors.begin(), neighbor_neighbors.end());
            }

            i++;
        }
    }

    void publishClusterMarkers(const std::vector<std::vector<Eigen::Vector2d>>& clusters,
                              int closest_cluster_idx,
                              const std_msgs::msg::Header& header) {
        visualization_msgs::msg::MarkerArray marker_array;

        // Delete old markers
        visualization_msgs::msg::Marker delete_marker;
        delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_array.markers.push_back(delete_marker);

        // Create markers for each cluster
        for (size_t i = 0; i < clusters.size(); ++i) {
            visualization_msgs::msg::Marker marker;
            marker.header = header;
            marker.ns = "laser_clusters";
            marker.id = i;
            marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;

            for (const auto& p : clusters[i]) {
                geometry_msgs::msg::Point pt;
                pt.x = p.x();
                pt.y = p.y();
                pt.z = 0.0;
                marker.points.push_back(pt);
            }

            marker.scale.x = 0.1;
            marker.scale.y = 0.1;
            marker.scale.z = 0.1;

            // Highlight closest cluster
            if (static_cast<int>(i) == closest_cluster_idx) {
                marker.color.r = 1.0;
                marker.color.g = 0.0;
                marker.color.b = 0.0;
                marker.color.a = 1.0;
            } else {
                marker.color.r = 0.0;
                marker.color.g = 1.0;
                marker.color.b = 1.0;
                marker.color.a = 0.6;
            }

            marker_array.markers.push_back(marker);
        }

        marker_pub_->publish(marker_array);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LaserScanObstacleDetector>());
    rclcpp::shutdown();
    return 0;
}
