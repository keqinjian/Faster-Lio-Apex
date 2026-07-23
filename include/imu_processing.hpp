#ifndef FASTER_LIO_IMU_PROCESSING_H
#define FASTER_LIO_IMU_PROCESSING_H

#include <glog/logging.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>

#include "common_lib.h"
#include "so3_math.h"
#include "use-ikfom.hpp"
#include "utils.h"

namespace faster_lio {

inline bool time_list(const PointType &x, const PointType &y) { return (x.curvature < y.curvature); };

/// IMU Process and undistortion
class ImuProcess {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess();

    void Reset();
    void SetExtrinsic(const common::V3D &transl, const common::M3D &rot);
    void SetGyrCov(const common::V3D &scaler);
    void SetAccCov(const common::V3D &scaler);
    void SetGyrBiasCov(const common::V3D &b_g);
    void SetAccBiasCov(const common::V3D &b_a);
    void SetInitMinSamples(int value) { init_min_samples_ = value; }
    void SetInitMaxSamples(int value) { init_max_samples_ = value; }
    void SetInitMinDuration(double value) { init_min_duration_sec_ = value; }
    void SetInitGyrMeanMax(double value) { init_gyr_mean_max_ = value; }
    void SetInitGyrStdMax(double value) { init_gyr_std_max_ = value; }
    void SetInitAccStdMax(double value) { init_acc_std_max_ = value; }
    void SetInitAccNormRange(double min_value, double max_value) {
        init_acc_norm_min_ = min_value;
        init_acc_norm_max_ = max_value;
    }
    void SetExternalStationaryRequired(bool value) { require_external_stationary_ = value; }
    void SetExternalStationaryTimeout(double value) { external_stationary_timeout_sec_ = value; }
    /// 返回 true 表示外部确认窗口刚开始/中断，调用方应同时清空传感器同步队列。
    bool SetExternalStationaryConfirmed(bool value) {
        if (!imu_need_init_) {
            return false;
        }
        const auto now = std::chrono::steady_clock::now();
        const bool timed_out =
            external_stationary_time_valid_ &&
            std::chrono::duration<double>(now - external_stationary_confirm_time_).count() >
                external_stationary_timeout_sec_;
        const bool restart_window = !value || !external_stationary_confirmed_ ||
                                    !external_stationary_time_valid_ || timed_out;
        external_stationary_confirmed_ = value;
        external_stationary_time_valid_ = value;
        if (value) {
            external_stationary_confirm_time_ = now;
        }
        if (restart_window) {
            init_imu_buffer_.clear();
        }
        return restart_window;
    }
    void Process(const common::MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
                 PointCloudType::Ptr pcl_un_);

    /// APEX：静止初始化阶段得到的平均加速度模长，用于 IMU 加计与 g 同量级缩放（与 UndistortPcl 一致）
    const common::V3D &GetMeanAcc() const { return mean_acc_; }
    /// APEX：IMU 初始化是否完成；未完成时高频里程计不进行积分，避免 bias 未收敛
    bool IMUInited() const { return !imu_need_init_; }

    std::ofstream fout_imu_;
    Eigen::Matrix<double, 12, 12> Q_;
    common::V3D cov_acc_;
    common::V3D cov_gyr_;
    common::V3D cov_acc_scale_;
    common::V3D cov_gyr_scale_;
    common::V3D cov_bias_gyr_;
    common::V3D cov_bias_acc_;

   private:
    void IMUInit(const common::MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state);
    void UndistortPcl(const common::MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
                      PointCloudType &pcl_out);

    PointCloudType::Ptr cur_pcl_un_;
    sensor_msgs::ImuConstPtr last_imu_;
    std::deque<sensor_msgs::ImuConstPtr> v_imu_;
    std::vector<common::Pose6D> IMUpose_;
    std::vector<common::M3D> v_rot_pcl_;
    common::M3D Lidar_R_wrt_IMU_;
    common::V3D Lidar_T_wrt_IMU_;
    common::V3D mean_acc_;
    common::V3D mean_gyr_;
    common::V3D angvel_last_;
    common::V3D acc_s_last_;
    double last_lidar_end_time_ = 0;
    int init_iter_num_ = 1;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;
    std::deque<sensor_msgs::ImuConstPtr> init_imu_buffer_;
    int init_min_samples_ = 200;
    int init_max_samples_ = 2000;
    double init_min_duration_sec_ = 1.0;
    double init_gyr_mean_max_ = 0.15;
    double init_gyr_std_max_ = 0.02;
    double init_acc_std_max_ = 0.05;
    double init_acc_norm_min_ = 8.0;
    double init_acc_norm_max_ = 12.0;
    bool require_external_stationary_ = false;
    bool external_stationary_confirmed_ = false;
    double external_stationary_timeout_sec_ = 0.5;
    bool external_stationary_time_valid_ = false;
    std::chrono::steady_clock::time_point external_stationary_confirm_time_;
};

inline ImuProcess::ImuProcess() : b_first_frame_(true), imu_need_init_(true) {
    init_iter_num_ = 1;
    Q_ = process_noise_cov();
    cov_acc_ = common::V3D(0.1, 0.1, 0.1);
    cov_gyr_ = common::V3D(0.1, 0.1, 0.1);
    cov_bias_gyr_ = common::V3D(0.0001, 0.0001, 0.0001);
    cov_bias_acc_ = common::V3D(0.0001, 0.0001, 0.0001);
    mean_acc_ = common::V3D(0, 0, -1.0);
    mean_gyr_ = common::V3D(0, 0, 0);
    angvel_last_ = common::Zero3d;
    Lidar_T_wrt_IMU_ = common::Zero3d;
    Lidar_R_wrt_IMU_ = common::Eye3d;
    last_imu_.reset(new sensor_msgs::Imu());
}

inline ImuProcess::~ImuProcess() {}

inline void ImuProcess::Reset() {
    mean_acc_ = common::V3D(0, 0, -1.0);
    mean_gyr_ = common::V3D(0, 0, 0);
    angvel_last_ = common::Zero3d;
    imu_need_init_ = true;
    init_iter_num_ = 1;
    v_imu_.clear();
    init_imu_buffer_.clear();
    IMUpose_.clear();
    last_imu_.reset(new sensor_msgs::Imu());
    cur_pcl_un_.reset(new PointCloudType());
}

inline void ImuProcess::SetExtrinsic(const common::V3D &transl, const common::M3D &rot) {
    Lidar_T_wrt_IMU_ = transl;
    Lidar_R_wrt_IMU_ = rot;
}

inline void ImuProcess::SetGyrCov(const common::V3D &scaler) { cov_gyr_scale_ = scaler; }

inline void ImuProcess::SetAccCov(const common::V3D &scaler) { cov_acc_scale_ = scaler; }

inline void ImuProcess::SetGyrBiasCov(const common::V3D &b_g) { cov_bias_gyr_ = b_g; }

inline void ImuProcess::SetAccBiasCov(const common::V3D &b_a) { cov_bias_acc_ = b_a; }

inline void ImuProcess::IMUInit(const common::MeasureGroup &meas,
                                esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state) {
    /** 1. initializing the gravity_, gyro bias, acc and gyro covariance
     ** 2. normalize the acceleration measurenments to unit gravity_ **/

    if (b_first_frame_) {
        Reset();
        b_first_frame_ = false;
    }
    if (require_external_stationary_) {
        const auto now = std::chrono::steady_clock::now();
        const bool confirmation_fresh =
            external_stationary_confirmed_ &&
            external_stationary_time_valid_ &&
            std::chrono::duration<double>(now - external_stationary_confirm_time_).count() <=
                external_stationary_timeout_sec_;
        if (!confirmation_fresh) {
            init_imu_buffer_.clear();
            return;
        }
    }

    for (const auto &imu : meas.imu_) {
        if (!init_imu_buffer_.empty() &&
            imu->header.stamp <= init_imu_buffer_.back()->header.stamp) {
            init_imu_buffer_.clear();
        }
        init_imu_buffer_.push_back(imu);
        while (init_imu_buffer_.size() > static_cast<std::size_t>(init_max_samples_)) {
            init_imu_buffer_.pop_front();
        }
    }
    if (init_imu_buffer_.size() < static_cast<std::size_t>(init_min_samples_)) {
        return;
    }

    const double duration = (init_imu_buffer_.back()->header.stamp -
                             init_imu_buffer_.front()->header.stamp).toSec();
    if (duration < init_min_duration_sec_) {
        return;
    }

    mean_acc_.setZero();
    mean_gyr_.setZero();
    for (const auto &imu : init_imu_buffer_) {
        mean_acc_ += common::V3D(imu->linear_acceleration.x,
                                 imu->linear_acceleration.y,
                                 imu->linear_acceleration.z);
        mean_gyr_ += common::V3D(imu->angular_velocity.x,
                                 imu->angular_velocity.y,
                                 imu->angular_velocity.z);
    }
    const double sample_count = static_cast<double>(init_imu_buffer_.size());
    mean_acc_ /= sample_count;
    mean_gyr_ /= sample_count;

    cov_acc_.setZero();
    cov_gyr_.setZero();
    for (const auto &imu : init_imu_buffer_) {
        const common::V3D acc(imu->linear_acceleration.x,
                              imu->linear_acceleration.y,
                              imu->linear_acceleration.z);
        const common::V3D gyr(imu->angular_velocity.x,
                              imu->angular_velocity.y,
                              imu->angular_velocity.z);
        cov_acc_ += (acc - mean_acc_).cwiseProduct(acc - mean_acc_);
        cov_gyr_ += (gyr - mean_gyr_).cwiseProduct(gyr - mean_gyr_);
    }
    cov_acc_ /= std::max(1.0, sample_count - 1.0);
    cov_gyr_ /= std::max(1.0, sample_count - 1.0);

    const double acc_std_max = cov_acc_.cwiseMax(0.0).cwiseSqrt().maxCoeff();
    const double gyr_std_max = cov_gyr_.cwiseMax(0.0).cwiseSqrt().maxCoeff();
    const bool stationary = mean_gyr_.norm() <= init_gyr_mean_max_ &&
                            gyr_std_max <= init_gyr_std_max_ &&
                            acc_std_max <= init_acc_std_max_ &&
                            std::isfinite(mean_acc_.norm()) &&
                            mean_acc_.norm() >= init_acc_norm_min_ &&
                            mean_acc_.norm() <= init_acc_norm_max_;
    if (!stationary) {
        LOG(WARNING) << "IMU initialization rejected (vehicle not stationary): |gyr_mean|="
                     << mean_gyr_.norm() << ", gyr_std_max=" << gyr_std_max
                     << ", acc_std_max=" << acc_std_max
                     << ", |acc_mean|=" << mean_acc_.norm();
        // 丢弃运动窗口，只保留最后一个样本作为新静止候选窗口起点。
        const auto last = init_imu_buffer_.back();
        init_imu_buffer_.clear();
        init_imu_buffer_.push_back(last);
        return;
    }

    state_ikfom init_state = kf_state.get_x();
    init_state.grav = S2(-mean_acc_ / mean_acc_.norm() * common::G_m_s2);

    init_state.bg = mean_gyr_;
    init_state.offset_T_L_I = Lidar_T_wrt_IMU_;
    init_state.offset_R_L_I = Lidar_R_wrt_IMU_;
    kf_state.change_x(init_state);

    esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_P = kf_state.get_P();
    init_P.setIdentity();
    init_P(6, 6) = init_P(7, 7) = init_P(8, 8) = 0.00001;
    init_P(9, 9) = init_P(10, 10) = init_P(11, 11) = 0.00001;
    init_P(15, 15) = init_P(16, 16) = init_P(17, 17) = 0.0001;
    init_P(18, 18) = init_P(19, 19) = init_P(20, 20) = 0.001;
    init_P(21, 21) = init_P(22, 22) = 0.00001;
    kf_state.change_P(init_P);
    last_imu_ = init_imu_buffer_.back();
    cov_acc_ = cov_acc_scale_;
    cov_gyr_ = cov_gyr_scale_;
    imu_need_init_ = false;
    LOG(INFO) << "IMU Initial Done after " << init_imu_buffer_.size()
              << " stationary samples over " << duration << " s";
    init_imu_buffer_.clear();
}

inline void ImuProcess::UndistortPcl(
    const common::MeasureGroup &meas,
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
    PointCloudType &pcl_out) {
    /*** add the imu_ of the last frame-tail to the of current frame-head ***/
    auto v_imu = meas.imu_;
    v_imu.push_front(last_imu_);
    const double &imu_beg_time = v_imu.front()->header.stamp.toSec();
    const double &imu_end_time = v_imu.back()->header.stamp.toSec();
    const double &pcl_beg_time = meas.lidar_bag_time_;
    const double &pcl_end_time = meas.lidar_end_time_;

    /*** sort point clouds by offset time ***/
    pcl_out = *(meas.lidar_);
    sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);

    /*** Initialize IMU pose ***/
    state_ikfom imu_state = kf_state.get_x();
    IMUpose_.clear();
    IMUpose_.push_back(common::set_pose6d(0.0, acc_s_last_, angvel_last_, imu_state.vel, imu_state.pos,
                                          imu_state.rot.toRotationMatrix()));

    /*** forward propagation at each imu_ point ***/
    common::V3D angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
    common::M3D R_imu;

    double dt = 0;

    input_ikfom in;
    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++) {
        auto &&head = *(it_imu);
        auto &&tail = *(it_imu + 1);

        if (tail->header.stamp.toSec() < last_lidar_end_time_) {
            continue;
        }

        angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
            0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
            0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
        acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
            0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
            0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

        acc_avr = acc_avr * common::G_m_s2 / mean_acc_.norm();  // - state_inout.ba;

        if (head->header.stamp.toSec() < last_lidar_end_time_) {
            dt = tail->header.stamp.toSec() - last_lidar_end_time_;
        } else {
            dt = tail->header.stamp.toSec() - head->header.stamp.toSec();
        }

        in.acc = acc_avr;
        in.gyro = angvel_avr;
        Q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
        Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
        Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
        Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
        kf_state.predict(dt, Q_, in);

        /* save the poses at each IMU measurements */
        imu_state = kf_state.get_x();
        angvel_last_ = angvel_avr - imu_state.bg;
        acc_s_last_ = imu_state.rot * (acc_avr - imu_state.ba);
        for (int i = 0; i < 3; i++) {
            acc_s_last_[i] += imu_state.grav[i];
        }

        double &&offs_t = tail->header.stamp.toSec() - pcl_beg_time;
        IMUpose_.emplace_back(common::set_pose6d(offs_t, acc_s_last_, angvel_last_, imu_state.vel, imu_state.pos,
                                                 imu_state.rot.toRotationMatrix()));
    }

    /*** calculated the pos and attitude prediction at the frame-end ***/
    double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
    dt = note * (pcl_end_time - imu_end_time);
    kf_state.predict(dt, Q_, in);

    imu_state = kf_state.get_x();
    last_imu_ = meas.imu_.back();
    last_lidar_end_time_ = pcl_end_time;

    /*** undistort each lidar point (backward propagation) ***/
    if (pcl_out.points.empty()) {
        return;
    }
    auto it_pcl = pcl_out.points.end() - 1;
    for (auto it_kp = IMUpose_.end() - 1; it_kp != IMUpose_.begin(); it_kp--) {
        auto head = it_kp - 1;
        auto tail = it_kp;
        R_imu = common::MatFromArray(head->rot);
        vel_imu = common::VecFromArray(head->vel);
        pos_imu = common::VecFromArray(head->pos);
        acc_imu = common::VecFromArray(tail->acc);
        angvel_avr = common::VecFromArray(tail->gyr);

        for (; it_pcl->curvature / double(1000) > head->offset_time; it_pcl--) {
            dt = it_pcl->curvature / double(1000) - head->offset_time;

            /* Transform to the 'end' frame, using only the rotation
             * Note: Compensation direction is INVERSE of Frame's moving direction
             * So if we want to compensate a point at timestamp-i to the frame-e
             * p_compensate = R_imu_e ^ T * (R_i * P_i + T_ei) where T_ei is represented in global frame */
            common::M3D R_i(R_imu * Exp(angvel_avr, dt));

            common::V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            common::V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos);
            common::V3D p_compensate =
                imu_state.offset_R_L_I.conjugate() *
                (imu_state.rot.conjugate() * (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei) -
                 imu_state.offset_T_L_I);  // not accurate!

            // save Undistorted points and their rotation
            it_pcl->x = p_compensate(0);
            it_pcl->y = p_compensate(1);
            it_pcl->z = p_compensate(2);

            if (it_pcl == pcl_out.points.begin()) {
                break;
            }
        }
    }
}

inline void ImuProcess::Process(
    const common::MeasureGroup &meas,
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
    PointCloudType::Ptr cur_pcl_un_) {
    if (cur_pcl_un_) {
        cur_pcl_un_->clear();
    }
    if (meas.imu_.empty()) {
        return;
    }

    ROS_ASSERT(meas.lidar_ != nullptr);
    for (const auto &imu : meas.imu_) {
        const auto &a = imu->linear_acceleration;
        const auto &w = imu->angular_velocity;
        if (!std::isfinite(imu->header.stamp.toSec()) ||
            !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
            !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z)) {
            LOG(ERROR) << "Reject IMU package containing non-finite values";
            return;
        }
    }

    if (imu_need_init_) {
        IMUInit(meas, kf_state);
        return;
    }

    Timer::Evaluate([&, this]() { UndistortPcl(meas, kf_state, *cur_pcl_un_); }, "Undistort Pcl");
}
}  // namespace faster_lio

#endif
