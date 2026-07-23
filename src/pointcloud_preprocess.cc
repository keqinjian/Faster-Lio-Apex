#include "pointcloud_preprocess.h"

#include <glog/logging.h>
#include <algorithm>
#include <cmath>  // APEX：Avia/Livox 盲区判断使用 std::abs(float)
#include <execution>

namespace faster_lio {

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = pfilt_num;
}

void PointCloudPreprocess::Process(const livox_ros_driver::CustomMsg::ConstPtr &msg, PointCloudType::Ptr &pcl_out) {
    if (point_filter_num_ <= 0 || num_scans_ <= 0) {
        LOG(ERROR) << "Invalid preprocess parameters: point_filter_num and scan_line must be positive";
        pcl_out->clear();
        return;
    }
    AviaHandler(msg);
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::Process(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudType::Ptr &pcl_out) {
    cloud_out_.clear();
    if (point_filter_num_ <= 0 || num_scans_ <= 0) {
        LOG(ERROR) << "Invalid preprocess parameters: point_filter_num and scan_line must be positive";
        pcl_out->clear();
        return;
    }
    switch (lidar_type_) {
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        case LidarType::HESAIxt32:
        case LidarType::ROBOSENSE:
            HesaiHandler(msg);
            break;

        case LidarType::LIVOX:
            LivoxHandler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type";
            break;
    }
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::AviaHandler(const livox_ros_driver::CustomMsg::ConstPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();
    const int plsize = static_cast<int>(std::min<std::size_t>(msg->point_num, msg->points.size()));

    // APEX 修复：点数为 0 或 1 时 plsize-1 无符号下溢、且并行循环会越界，直接丢弃本帧
    if (plsize < 2) {
        return;
    }

    cloud_out_.reserve(plsize);
    cloud_full_.resize(plsize);

    std::vector<char> is_valid_pt(plsize, false);
    std::vector<uint> index(plsize - 1);
    for (uint i = 0; i < plsize - 1; ++i) {
        index[i] = i + 1;  // 从1开始
    }

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
        if ((msg->points[i].line < num_scans_) &&
            ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00) &&
            std::isfinite(msg->points[i].x) && std::isfinite(msg->points[i].y) &&
            std::isfinite(msg->points[i].z)) {
            if (i % point_filter_num_ == 0) {
                cloud_full_[i].x = msg->points[i].x;
                cloud_full_[i].y = msg->points[i].y;
                cloud_full_[i].z = msg->points[i].z;
                cloud_full_[i].intensity = msg->points[i].reflectivity;
                cloud_full_[i].curvature = static_cast<float>(msg->points[i].offset_time) / static_cast<float>(1000000);
                // curvature 存点时间（ms）；offset_time 为纳秒
                // APEX：邻点差分须读原始 msg->points[i-1]，禁止读 cloud_full_[i-1]（par_unseq 并行写序未定，会竞态/脏读）
                // APEX：blind 条件须加括号，修复原版 (A||B||C&&D) 被解析成 (A||B||(C&&D)) 导致 blind 常失效
                const float dx = msg->points[i].x - msg->points[i - 1].x;
                const float dy = msg->points[i].y - msg->points[i - 1].y;
                const float dz = msg->points[i].z - msg->points[i - 1].z;
                const float range_sq = cloud_full_[i].x * cloud_full_[i].x +
                                       cloud_full_[i].y * cloud_full_[i].y +
                                       cloud_full_[i].z * cloud_full_[i].z;
                if (((std::abs(dx) > 1e-7f) || (std::abs(dy) > 1e-7f) || (std::abs(dz) > 1e-7f)) &&
                    (range_sq > static_cast<float>(blind_ * blind_))) {
                    is_valid_pt[i] = true;
                }
            }
        }
    });

    for (uint i = 1; i < plsize; i++) {
        if (is_valid_pt[i]) {
            cloud_out_.points.push_back(cloud_full_[i]);
        }
    }
}

void PointCloudPreprocess::Oust64Handler(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    cloud_out_.reserve(plsize);

    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num_ != 0) continue;
        if (!std::isfinite(pl_orig.points[i].x) || !std::isfinite(pl_orig.points[i].y) ||
            !std::isfinite(pl_orig.points[i].z) || !std::isfinite(pl_orig.points[i].intensity) ||
            pl_orig.points[i].ring >= num_scans_) {
            continue;
        }

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind_ * blind_)) continue;

        Eigen::Vector3d pt_vec;
        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.curvature = pl_orig.points[i].t / 1e6;  // curvature unit: ms

        cloud_out_.points.push_back(added_pt);
    }
}

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    cloud_out_.reserve(plsize);
    if (plsize == 0) {
        return;
    }

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 3.61;  // scan angular velocity
    std::vector<bool> is_first(num_scans_, true);
    std::vector<double> yaw_fp(num_scans_, 0.0);    // yaw of first scan point
    std::vector<float> yaw_last(num_scans_, 0.0);   // yaw of last scan point
    std::vector<float> time_last(num_scans_, 0.0);  // last offset time
    /*****************************************************************/

    given_offset_time_ = std::isfinite(pl_orig.points[plsize - 1].time) &&
                         pl_orig.points[plsize - 1].time > 0;

    for (int i = 0; i < plsize; i++) {
        if (!std::isfinite(pl_orig.points[i].x) || !std::isfinite(pl_orig.points[i].y) ||
            !std::isfinite(pl_orig.points[i].z) || !std::isfinite(pl_orig.points[i].intensity) ||
            !std::isfinite(pl_orig.points[i].time) || pl_orig.points[i].ring >= num_scans_) {
            continue;
        }
        PointType added_pt;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = pl_orig.points[i].time * time_scale_;  // curvature unit: ms

        if (!given_offset_time_) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num_ == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind_ * blind_)) {
                cloud_out_.points.push_back(added_pt);
            }
        }
    }
}

void PointCloudPreprocess::HesaiHandler(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    cloud_out_.reserve(plsize);
    if (plsize == 0) {
        return;
    }

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 3.61;  // scan angular velocity
    std::vector<bool> is_first(num_scans_, true);
    std::vector<double> yaw_fp(num_scans_, 0.0);    // yaw of first scan point
    std::vector<float> yaw_last(num_scans_, 0.0);   // yaw of last scan point
    std::vector<float> time_last(num_scans_, 0.0);  // last offset time
    /*****************************************************************/

    given_offset_time_ = std::isfinite(pl_orig.points[plsize - 1].timestamp) &&
                         pl_orig.points[plsize - 1].timestamp > 0;

    double time_head = 0.0;
    bool found_finite_time = false;
    for (const auto &point : pl_orig.points) {
        if (std::isfinite(point.timestamp)) {
            time_head = point.timestamp;
            found_finite_time = true;
            break;
        }
    }
    if (!found_finite_time) {
        return;
    }

    for (int i = 0; i < plsize; i++) {
        if (!std::isfinite(pl_orig.points[i].x) || !std::isfinite(pl_orig.points[i].y) ||
            !std::isfinite(pl_orig.points[i].z) || !std::isfinite(pl_orig.points[i].intensity) ||
            !std::isfinite(pl_orig.points[i].timestamp) || pl_orig.points[i].ring >= num_scans_) {
            continue;
        }
        PointType added_pt;

        added_pt.normal_x = 0;
        added_pt.normal_y = 0;
        added_pt.normal_z = 0;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.curvature = (pl_orig.points[i].timestamp - time_head) * 1000.f;  // curvature unit: ms

        if (!given_offset_time_) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.curvature = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.curvature;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.curvature;
        }

        if (i % point_filter_num_ == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind_ * blind_)) {
                cloud_out_.points.push_back(added_pt);
            }
        }
    }
}

void PointCloudPreprocess::LivoxHandler(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<livox_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();

    // APEX 修复：同 AviaHandler，避免 plsize-1 下溢及对 pl_orig.points[0] 的不安全访问
    if (plsize < 2) {
        return;
    }

    cloud_out_.reserve(plsize);
    cloud_full_.resize(plsize);

    std::vector<char> is_valid_pt(plsize, false);
    std::vector<uint> index(plsize - 1);
    for (uint i = 0; i < plsize - 1; ++i) {
        index[i] = i + 1;  // 从1开始
    }

    double timebase = 0.0;
    bool found_finite_time = false;
    for (const auto &point : pl_orig.points) {
        if (std::isfinite(point.timestamp)) {
            timebase = point.timestamp;
            found_finite_time = true;
            break;
        }
    }
    if (!found_finite_time) {
        return;
    }

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
        if ((pl_orig.points[i].line < num_scans_) &&
            ((pl_orig.points[i].tag & 0x30) == 0x10 || (pl_orig.points[i].tag & 0x30) == 0x00) &&
            std::isfinite(pl_orig.points[i].x) && std::isfinite(pl_orig.points[i].y) &&
            std::isfinite(pl_orig.points[i].z) && std::isfinite(pl_orig.points[i].timestamp)) {
            if (i % point_filter_num_ == 0) {
                const double relative_time = pl_orig.points[i].timestamp - timebase;
                if (!std::isfinite(relative_time)) {
                    return;
                }
                cloud_full_[i].x = pl_orig.points[i].x;
                cloud_full_[i].y = pl_orig.points[i].y;
                cloud_full_[i].z = pl_orig.points[i].z;
                cloud_full_[i].intensity = pl_orig.points[i].intensity;
                cloud_full_[i].curvature =
                    static_cast<float>(relative_time) / static_cast<float>(1000000);
                // curvature 为相对 timebase 的时间（ms）
                // APEX：邻点与 blind 逻辑同 AviaHandler（读 pl_orig、括号分组）
                const float dx = pl_orig.points[i].x - pl_orig.points[i - 1].x;
                const float dy = pl_orig.points[i].y - pl_orig.points[i - 1].y;
                const float dz = pl_orig.points[i].z - pl_orig.points[i - 1].z;
                const float range_sq = cloud_full_[i].x * cloud_full_[i].x +
                                       cloud_full_[i].y * cloud_full_[i].y +
                                       cloud_full_[i].z * cloud_full_[i].z;
                if (((std::abs(dx) > 1e-7f) || (std::abs(dy) > 1e-7f) || (std::abs(dz) > 1e-7f)) &&
                    (range_sq > static_cast<float>(blind_ * blind_))) {
                    is_valid_pt[i] = true;
                }
            }
        }
    });

    for (uint i = 1; i < plsize; i++) {
        if (is_valid_pt[i]) {
            cloud_out_.points.push_back(cloud_full_[i]);
        }
    }
}

}  // namespace faster_lio
