// Runs one odometry method on the scans written by export_bag.py. Replication tool, not part of the authors' code.
//
//   compare_odometry <scans.bin> <method> <beta> <poses.txt>
//
// method: kinematic   the authors' KinematicICP class (beta: "adaptive", "none", or the value of Eq. 10)
//         kiss        KISS-ICP v1.2.0 pipeline in the LiDAR frame, no wheel odometry
//         wo3d        KISS-ICP registration (6 DoF) started from the wheel odometry
//         wo2d        the same cost, kernel and threshold, correction limited to x, y, yaw (own implementation)
// All methods use one thread, 1 m voxels, 100 m range and scan deskewing.
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <kiss_icp/core/Preprocessing.hpp>
#include <kiss_icp/core/Registration.hpp>
#include <kiss_icp/core/Threshold.hpp>
#include <kiss_icp/core/VoxelHashMap.hpp>
#include <kiss_icp/core/VoxelUtils.hpp>
#include <kiss_icp/pipeline/KissICP.hpp>
#include <memory>
#include <sophus/se3.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "kinematic_icp/pipeline/KinematicICP.hpp"

namespace {
using Points = std::vector<Eigen::Vector3d>;
constexpr double kVoxelSize = 1.0;
constexpr double kMaxRange = 100.0;
constexpr unsigned int kPointsPerVoxel = 20;

struct Scan {
    double stamp = 0.0;
    Sophus::SE3d wheel_delta;
    Points points;
    std::vector<double> times;
};

template <typename T>
void Read(std::ifstream &in, T *data, std::size_t count) {
    in.read(reinterpret_cast<char *>(data), static_cast<std::streamsize>(count * sizeof(T)));
}

// tx ty tz qx qy qz qw
Sophus::SE3d ReadPose(std::ifstream &in) {
    double v[7];
    Read(in, v, 7);
    return {Eigen::Quaterniond(v[6], v[3], v[4], v[5]).normalized(), Eigen::Vector3d(v[0], v[1], v[2])};
}

bool ReadScan(std::ifstream &in, Scan &scan) {
    Read(in, &scan.stamp, 1);
    if (!in) return false;
    scan.wheel_delta = ReadPose(in);
    std::uint32_t n = 0;
    Read(in, &n, 1);
    std::vector<float> raw(4 * static_cast<std::size_t>(n));
    Read(in, raw.data(), raw.size());
    if (!in) throw std::runtime_error("truncated scan file");
    scan.points.resize(n);
    scan.times.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        scan.points[i] = Eigen::Vector3d(raw[4 * i], raw[4 * i + 1], raw[4 * i + 2]);
        scan.times[i] = raw[4 * i + 3];
    }
    return true;
}

class Method {
public:
    virtual ~Method() = default;
    virtual void Register(const Scan &scan) = 0;
    virtual Sophus::SE3d Pose() const = 0;
};

class Kinematic : public Method {
public:
    Kinematic(const Sophus::SE3d &start, const Sophus::SE3d &extrinsic, const std::string &beta)
        : extrinsic_(extrinsic) {
        kinematic_icp::pipeline::Config config;
        config.deskew = true;
        if (beta == "none") {
            config.use_adaptive_odometry_regularization = false;
        } else if (beta != "adaptive") {
            config.use_adaptive_odometry_regularization = false;
            config.fixed_regularization = 1.0 / std::stod(beta);  // the code adds 1/beta, see Eq. 10
        }
        icp_ = std::make_unique<kinematic_icp::pipeline::KinematicICP>(config);
        icp_->SetPose(start);
    }
    void Register(const Scan &scan) override {
        if (scan.wheel_delta.log().norm() <= 1e-3) return;  // same rule as LidarOdometryServer.cpp
        icp_->RegisterFrame(scan.points, scan.times, extrinsic_, scan.wheel_delta);
    }
    Sophus::SE3d Pose() const override { return icp_->pose(); }

private:
    Sophus::SE3d extrinsic_;
    std::unique_ptr<kinematic_icp::pipeline::KinematicICP> icp_;
};

class Kiss : public Method {
public:
    Kiss(const Sophus::SE3d &start, const Sophus::SE3d &extrinsic) : extrinsic_(extrinsic) {
        kiss_icp::pipeline::KISSConfig config;
        config.voxel_size = kVoxelSize;
        config.max_range = kMaxRange;
        config.min_range = 0.0;
        config.max_num_threads = 1;
        config.deskew = true;
        icp_ = std::make_unique<kiss_icp::pipeline::KissICP>(config);
        icp_->pose() = start * extrinsic;
    }
    void Register(const Scan &scan) override { icp_->RegisterFrame(scan.points, scan.times); }
    Sophus::SE3d Pose() const override { return icp_->pose() * extrinsic_.inverse(); }

private:
    Sophus::SE3d extrinsic_;
    std::unique_ptr<kiss_icp::pipeline::KissICP> icp_;
};

class WheelKiss : public Method {
public:
    WheelKiss(const Sophus::SE3d &start, const Sophus::SE3d &extrinsic, bool planar)
        : pose_(start), extrinsic_(extrinsic), planar_(planar) {}

    void Register(const Scan &scan) override {
        if (scan.wheel_delta.log().norm() <= 1e-3) return;
        const Sophus::SE3d delta_lidar = extrinsic_.inverse() * scan.wheel_delta * extrinsic_;
        Points frame = preprocessor_.Preprocess(scan.points, scan.times, delta_lidar);
        for (auto &p : frame) p = extrinsic_ * p;
        const Points map_points = kiss_icp::VoxelDownsample(frame, kVoxelSize * 0.5);
        const Points source = kiss_icp::VoxelDownsample(map_points, kVoxelSize * 1.5);
        const double sigma = threshold_.ComputeThreshold();
        const Sophus::SE3d guess = pose_ * scan.wheel_delta;
        const Sophus::SE3d pose =
            planar_ ? AlignPlanar(source, guess, 3.0 * sigma, sigma / 3.0)
                    : registration_.AlignPointsToMap(source, map_, guess, 3.0 * sigma, sigma / 3.0);
        threshold_.UpdateModelDeviation(guess.inverse() * pose);
        map_.Update(map_points, pose);
        pose_ = pose;
    }
    Sophus::SE3d Pose() const override { return pose_; }

private:
    Sophus::SE3d AlignPlanar(const Points &source, const Sophus::SE3d &guess, double max_distance, double kernel) const {
        Sophus::SE3d estimate = guess;
        if (map_.Empty()) return estimate;
        for (int i = 0; i < 500; ++i) {
            Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
            Eigen::Vector3d g = Eigen::Vector3d::Zero();
            const Eigen::Matrix3d R = estimate.rotationMatrix();
            for (const auto &s : source) {
                const Eigen::Vector3d p = estimate * s;
                const auto [q, distance] = map_.GetClosestNeighbor(p);
                if (!(distance < max_distance)) continue;
                const Eigen::Vector3d r = p - q;
                Eigen::Matrix3d J;
                J << R.col(0), R.col(1), R * Eigen::Vector3d(-s.y(), s.x(), 0.0);
                const double w = kernel * kernel / ((kernel + r.squaredNorm()) * (kernel + r.squaredNorm()));
                H += w * J.transpose() * J;
                g += w * J.transpose() * r;
            }
            const Eigen::Vector3d dx = H.ldlt().solve(-g);
            Sophus::SE3d::Tangent twist = Sophus::SE3d::Tangent::Zero();
            twist(0) = dx(0);
            twist(1) = dx(1);
            twist(5) = dx(2);
            estimate = estimate * Sophus::SE3d::exp(twist);
            if (dx.norm() < 1e-4) break;
        }
        return estimate;
    }

    Sophus::SE3d pose_;
    Sophus::SE3d extrinsic_;
    bool planar_;
    kiss_icp::Preprocessor preprocessor_{kMaxRange, 0.0, true, 1};
    kiss_icp::Registration registration_{500, 1e-4, 1};
    kiss_icp::VoxelHashMap map_{kVoxelSize, kMaxRange, kPointsPerVoxel};
    kiss_icp::AdaptiveThreshold threshold_{2.0, 0.1, kMaxRange};
};
}  // namespace

int main(int argc, char **argv) {
    if (argc != 5) {
        std::cerr << "usage: compare_odometry <scans.bin> <method> <beta> <poses.txt>\n";
        return 2;
    }
    std::ifstream in(argv[1], std::ios::binary);
    std::ofstream out(argv[4]);
    if (!in || !out) {
        std::cerr << "cannot open the input or output file\n";
        return 2;
    }
    const std::string name = argv[2];
    const Sophus::SE3d extrinsic = ReadPose(in);
    const Sophus::SE3d start = ReadPose(in);
    std::unique_ptr<Method> method;
    if (name == "kinematic") {
        method = std::make_unique<Kinematic>(start, extrinsic, argv[3]);
    } else if (name == "kiss") {
        method = std::make_unique<Kiss>(start, extrinsic);
    } else if (name == "wo3d" || name == "wo2d") {
        method = std::make_unique<WheelKiss>(start, extrinsic, name == "wo2d");
    } else {
        std::cerr << "unknown method " << name << "\n";
        return 2;
    }
    Scan scan;
    double seconds = 0.0;
    std::size_t count = 0;
    while (ReadScan(in, scan)) {
        const auto begin = std::chrono::steady_clock::now();
        method->Register(scan);
        seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        ++count;
        const Sophus::SE3d pose = method->Pose();
        const Eigen::Quaterniond q = pose.unit_quaternion();
        out << std::fixed << std::setprecision(6) << scan.stamp << std::setprecision(9);
        for (const double v : {pose.translation().x(), pose.translation().y(), pose.translation().z(), q.x(), q.y(), q.z(), q.w()}) {
            out << " " << v;
        }
        out << "\n";
    }
    if (count == 0) return 1;
    std::cout << name << " " << argv[3] << ": " << count << " scans, " << std::fixed << std::setprecision(2)
              << 1000.0 * seconds / static_cast<double>(count) << " ms per scan\n";
    return 0;
}
