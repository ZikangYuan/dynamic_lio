// Dynamic point detection of Dynamic-LIO on SemanticKITTI scans with GIVEN poses.
//
// usage: kitti_windows <velodyne dir> <first frame> <last frame> <pose file> <output dir> [rings]
//
// The authors evaluated KITTI (Tables II and III) with a LiDAR-only odometry that is not in the repository
// and is lost (issue 18). This driver is a stand-in written for the replication: it takes the poses from a
// file (12 numbers per scan, LiDAR to world) and calls the authors' own functions, unchanged, in the order of
// optimize() and stateEstimation(): standardCloudHandler, transformPoint, detectDynamicLabel, addPointsToMap,
// decidePoints, addDecidedPointsToTrueMap, removePointsFarFromLocation.
//
// The map is built, as in the node, from the down-sampled sweep. For the score every point of the
// sweep is labelled against that map. The output has one file per scan: float32 x, y, z (LiDAR frame) and
// a code: 0 static, 1 dynamic, 2 undetermined and later static, 3 undetermined and later dynamic.
//
// Compiled with -fno-access-control, because the functions are private members of the node.
#include <cstdio>
#include <iomanip>
#include <memory>
#include <sstream>
#include <unordered_map>

#include "lioOptimization.h"

namespace
{
const size_t kChunk = 200;  // decidePoints() erases from a vector one by one: slow for long vectors

struct Scan
{
    std::vector<point3D> points;
    std::vector<float> code;
};

// Reads a KITTI scan. The files have no ring numbers. With `rings` they are taken from the order of the points
// (one laser after the other, the highest first, each from azimuth 0 to 360 degrees); without it, the node
// computes the line from the vertical angle, as if the lasers were evenly spaced.
sensor_msgs::PointCloud2::Ptr readScan(const std::string &path, double stamp, bool rings)
{
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("cannot read " + path);
    pcl::PointCloud<velodyne_ros::Point> cloud;
    cloud.resize(file.tellg() / (4 * sizeof(float)));
    file.seekg(0);
    int laser = 0;
    double before = 0.0;
    for (auto &point : cloud)
    {
        float values[4];
        file.read(reinterpret_cast<char *>(values), sizeof(values));
        point.x = values[0];
        point.y = values[1];
        point.z = values[2];
        point.intensity = values[3];
        point.time = 0.0F;
        double azimuth = std::atan2(point.y, point.x);
        if (azimuth < 0.0) azimuth += 2.0 * M_PI;
        if (azimuth < before - M_PI) ++laser;
        before = azimuth;
        point.ring = rings ? std::max(63 - laser, 0) : 0;
    }
    if (rings) std::reverse(cloud.begin(), cloud.end());  // the node ignores rings if the last point has ring 0
    sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2());
    pcl::toROSMsg(cloud, *msg);
    msg->header.stamp = ros::Time().fromSec(stamp);
    return msg;
}

// Labels one frame against the map; returns the undetermined points and leaves those of the node alone.
std::vector<point3D> detect(lioOptimization &lio, cloudFrame &frame)
{
    std::vector<point3D> mine;
    lio.points_undecided.swap(mine);
    lio.detectDynamicLabel(lio.options.optimize_options, lio.voxel_map, &frame);
    lio.points_undecided.swap(mine);
    return mine;
}
}  // namespace

int main(int argc, char **argv)
{
    ros::init(argc, argv, "kitti_windows");
    if (argc != 6 && argc != 7)
    {
        std::cerr << "usage: kitti_windows <velodyne dir> <first> <last> <pose file> <output dir> [rings]" << std::endl;
        return 2;
    }
    const int first = std::stoi(argv[2]);
    const int last = std::stoi(argv[3]);
    const bool rings = argc == 7;
    std::ifstream poses(argv[4]);
    lioOptimization lio;
    const odometryOptions &options = lio.options;
    const double voxel = options.optimize_options.size_voxel_map;
    const int filter = lio.cloud_pro->point_filter_num;

    std::vector<Scan> scans;
    std::vector<point3D> pending;  // undetermined points of the full sweeps; index_frame is a key
    std::vector<std::pair<int, int>> keys;
    double seconds = 0.0;

    for (int number = first; number <= last; ++number)
    {
        std::ostringstream name;
        name << argv[1] << "/" << std::setw(6) << std::setfill('0') << number << ".bin";
        auto msg = readScan(name.str(), 1.0 + 0.1 * (number - first), rings);
        Eigen::Matrix<double, 3, 4, Eigen::RowMajor> pose;
        for (int i = 0; i < 12; ++i) poses >> pose.data()[i];
        if (!poses) throw std::runtime_error("the pose file is too short");
        Eigen::Quaterniond rotation(Eigen::Matrix3d(pose.leftCols<3>()));
        rotation.normalize();
        Eigen::Vector3d translation = pose.col(3);

        // The sweep of the node: labels of the ground, down-sampling.
        lio.standardCloudHandler(msg);
        std::unique_ptr<state> node_state(new state());
        node_state->rotation = rotation;
        node_state->translation = translation;
        cloudFrame frame(lio.lidar_buffer.front(), node_state.get());
        lio.lidar_buffer.pop();
        lio.time_buffer.pop();
        frame.frame_id = lio.index_frame;
        frame.time_sweep_end = msg->header.stamp.toSec();

        // The full sweep, only for the score.
        std::vector<point3D> full;
        double unused = 0.0;
        lio.cloud_pro->setPointFilterNum(1);
        lio.cloud_pro->process(msg, full, unused);
        lio.cloud_pro->setPointFilterNum(filter);
        cloudFrame dense(full, node_state.get());
        dense.frame_id = lio.index_frame;
        const int scan = scans.size();

        for (auto *cloud : {&frame, &dense})
            for (auto &point : cloud->point_frame)
                transformPoint(point, rotation, translation, lio.R_imu_lidar, lio.t_imu_lidar);
        for (size_t i = 0; i < dense.point_frame.size(); ++i)
            dense.point_frame[i].index_frame = static_cast<int>(keys.size() + i);

        const auto begin = std::chrono::steady_clock::now();
        if (frame.frame_id > 1)  // as in stateEstimation(): the first sweep goes into the map without a check
        {
            lio.detectDynamicLabel(options.optimize_options, lio.voxel_map, &frame);
            seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
            for (auto &point : detect(lio, dense)) pending.push_back(point);
        }
        Scan result;
        result.points = dense.point_frame;
        for (size_t i = 0; i < dense.point_frame.size(); ++i)
        {
            const point3D &point = dense.point_frame[i];
            keys.emplace_back(scan, static_cast<int>(i));
            result.code.push_back(point.is_dynamic ? 1.0F : (point.is_undecided ? 2.0F : 0.0F));
        }
        scans.push_back(result);

        lio.addPointsToMap(lio.voxel_map, &frame, voxel, options.max_num_points_in_voxel,
                           options.min_distance_points);

        // Second decision for the undetermined points of the full sweeps, before the map changes again.
        std::vector<point3D> open;
        for (size_t from = 0; from < pending.size(); from += kChunk)
        {
            std::vector<point3D> chunk(pending.begin() + from,
                                       pending.begin() + std::min(from + kChunk, pending.size()));
            std::unordered_map<int, bool> near;  // the points that this call can call dynamic
            for (const auto &point : chunk) near[point.index_frame] = (point.point - translation).norm() < 30.0;
            lio.points_undecided.swap(chunk);
            lio.decidePoints(options.optimize_options, &frame);
            lio.points_undecided.swap(chunk);
            for (const auto &point : chunk)
            {
                near.erase(point.index_frame);
                if (point.is_undecided) open.push_back(point);
            }
            for (const auto &item : near)  // erased: dynamic if it was near, else out of view (static)
                if (item.second) scans[keys[item.first].first].code[keys[item.first].second] = 3.0F;
        }
        pending.swap(open);

        lio.decidePoints(options.optimize_options, &frame);
        lio.addDecidedPointsToTrueMap(voxel, options.max_num_points_in_voxel, options.min_distance_points);
        lio.removePointsFarFromLocation(lio.voxel_map, translation, options.max_distance);
        lio.index_frame++;
    }

    for (size_t scan = 0; scan < scans.size(); ++scan)
    {
        std::ostringstream name;
        name << argv[5] << "/" << std::setw(6) << std::setfill('0') << first + scan << ".f32";
        std::ofstream out(name.str(), std::ios::binary);
        for (size_t i = 0; i < scans[scan].points.size(); ++i)
        {
            const Eigen::Vector3f xyz = scans[scan].points[i].raw_point.cast<float>();
            out.write(reinterpret_cast<const char *>(xyz.data()), 3 * sizeof(float));
            out.write(reinterpret_cast<const char *>(&scans[scan].code[i]), sizeof(float));
        }
    }
    std::cout << "[kitti] " << scans.size() << " scans, detection " << std::fixed << std::setprecision(2)
              << 1000.0 * seconds / scans.size() << " ms per down-sampled sweep" << std::endl;
    return 0;
}
