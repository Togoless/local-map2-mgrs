#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/common/transforms.h>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;

struct TumPose {
    double timestamp = 0.0;
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
};

bool LoadTumFile(const std::string& tum_path, std::vector<TumPose>& poses) {
    poses.clear();

    std::ifstream ifs(tum_path);
    if (!ifs.is_open()) {
        std::cerr << "[ERROR] Failed to open TUM file: " << tum_path << std::endl;
        return false;
    }

    std::string line;
    size_t line_num = 0;
    while (std::getline(ifs, line)) {
        ++line_num;

        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::stringstream ss(line);
        TumPose pose;
        ss >> pose.timestamp
           >> pose.tx >> pose.ty >> pose.tz
           >> pose.qx >> pose.qy >> pose.qz >> pose.qw;

        if (ss.fail()) {
            std::cerr << "[WARN] Skip invalid line " << line_num
                      << " in " << tum_path << std::endl;
            continue;
        }

        poses.push_back(pose);
    }

    if (poses.empty()) {
        std::cerr << "[ERROR] No valid poses loaded from: " << tum_path << std::endl;
        return false;
    }

    std::cout << "[INFO] Loaded " << poses.size() << " poses from " << tum_path << std::endl;
    return true;
}

CloudT::Ptr TumXYZToPointCloud(const std::vector<TumPose>& poses) {
    CloudT::Ptr cloud(new CloudT);
    cloud->points.reserve(poses.size());

    for (const auto& pose : poses) {
        cloud->push_back(PointT(
            static_cast<float>(pose.tx),
            static_cast<float>(pose.ty),
            static_cast<float>(pose.tz)));
    }

    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

bool SavePointCloudBinary(const std::string& path, const CloudT::Ptr& cloud) {
    if (!cloud) {
        std::cerr << "[ERROR] Null cloud, cannot save: " << path << std::endl;
        return false;
    }

    if (pcl::io::savePCDFile(path, *cloud, true) != 0) {
        std::cerr << "[ERROR] Failed to save PCD: " << path << std::endl;
        return false;
    }

    std::cout << "[INFO] Saved PCD: " << path
              << " (" << cloud->size() << " points)" << std::endl;
    return true;
}

CloudT::Ptr DownsampleVoxel(const CloudT::Ptr& cloud_in, float leaf_size) {
    if (!cloud_in) {
        std::cerr << "[ERROR] DownsampleVoxel got null cloud." << std::endl;
        return CloudT::Ptr(new CloudT);
    }

    CloudT::Ptr cloud_out(new CloudT);

    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(cloud_in);
    voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
    voxel.filter(*cloud_out);

    std::cout << "[INFO] Voxel downsample: "
              << cloud_in->size() << " -> " << cloud_out->size()
              << " (leaf=" << leaf_size << " m)" << std::endl;

    return cloud_out;
}

CloudT::Ptr DownsampleVoxel(const CloudT::Ptr& cloud_in, float leaf_x, float leaf_y, float leaf_z) {
    if (!cloud_in) {
        std::cerr << "[ERROR] DownsampleVoxel got null cloud." << std::endl;
        return CloudT::Ptr(new CloudT);
    }

    CloudT::Ptr cloud_out(new CloudT);

    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(cloud_in);
    voxel.setLeafSize(leaf_x, leaf_y, leaf_z);
    voxel.filter(*cloud_out);

    std::cout << "[INFO] Voxel downsample: "
              << cloud_in->size() << " -> " << cloud_out->size()
              << " (leaf_x=" << leaf_x
              << ", leaf_y=" << leaf_y
              << ", leaf_z=" << leaf_z << " m)" << std::endl;

    return cloud_out;
}

CloudT::Ptr RemoveOutliers(const CloudT::Ptr& cloud_in, int mean_k, double stddev_mul_thresh) {
    if (!cloud_in) {
        std::cerr << "[ERROR] RemoveOutliers got null cloud." << std::endl;
        return CloudT::Ptr(new CloudT);
    }

    CloudT::Ptr cloud_out(new CloudT);

    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(cloud_in);
    sor.setMeanK(mean_k);
    sor.setStddevMulThresh(stddev_mul_thresh);
    sor.filter(*cloud_out);

    std::cout << "[INFO] Outlier removal: "
              << cloud_in->size() << " -> " << cloud_out->size()
              << " (mean_k=" << mean_k
              << ", stddev_mul_thresh=" << stddev_mul_thresh << ")" << std::endl;

    return cloud_out;
}

void PrintUsage(const char* exe_name) {
    std::cout
        << "\nUsage:\n"
        << "  " << exe_name
        << " <input_map.pcd> <output_pcd1.pcd> <leaf_size> <enable_verify:0|1> [tum_file] [output_pcd2.pcd]\n\n"
        << "Function:\n"
        << "  1. Read input PCD\n"
        << "  2. Apply statistical outlier removal\n"
        << "  3. Voxel downsample in local frame (with adjustable z-weight for vehicle applications)\n"
        << "  4. Apply preset transform matrix\n"
        << "  5. Save transformed PCD as PCD1\n"
        << "  6. Optional verify mode: read TUM, use xyz as PCD2, save PCD2\n\n"
        << "Example (no verify):\n"
        << "  " << exe_name << " map.pcd map_mgrs.pcd 0.2 0\n\n"
        << "Example (with verify):\n"
        << "  " << exe_name << " map.pcd map_mgrs.pcd 0.2 1 gnss_pose_tum.txt gnss_map.pcd\n"
        << std::endl;
}

int main(int argc, char** argv) {
    // Fixed parameters
    const std::string input_pcd_path   = "../data/map3.pcd";
    const std::string output_pcd1_path = "../data/mgrs_map3.pcd";
    const float leaf_size              = 0.05f;
    const bool enable_verify           = true;
    const std::string tum_file_path    = "../data/gnss_pose_tum.txt";
    const std::string output_pcd2_path = "../data/gnss_map.pcd";

    if (leaf_size <= 0.0f) {
        std::cerr << "[ERROR] leaf_size must be > 0." << std::endl;
        return -1;
    }

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T << -0.78364816, -0.61935597,  0.04789308, 24965.5741,
          0.61924764, -0.78496927, -0.01885743, 89158.3034,
          0.04927406,  0.01488009,  0.99867445,    11.2521345,
          0.0,         0.0,         0.0,           1.0;

    std::cout << std::fixed << std::setprecision(8);
    std::cout << "[INFO] Preset transform matrix T:\n" << T << std::endl;

    CloudT::Ptr cloud_in(new CloudT);
    if (pcl::io::loadPCDFile<PointT>(input_pcd_path, *cloud_in) != 0) {
        std::cerr << "[ERROR] Failed to load input PCD: " << input_pcd_path << std::endl;
        return -1;
    }

    std::cout << "[INFO] Loaded input PCD: " << input_pcd_path
              << " (" << cloud_in->size() << " points)" << std::endl;

    // 1) 先进行离群点过滤
    CloudT::Ptr cloud_filtered = RemoveOutliers(cloud_in, 50, 1.0);
    if (!cloud_filtered || cloud_filtered->empty()) {
        std::cerr << "[ERROR] Filtered cloud is empty." << std::endl;
        return -1;
    }

    // 2) 体素下采样（local 坐标系），车载应用中 z 方向权重可调大
    CloudT::Ptr cloud_downsampled =
        DownsampleVoxel(cloud_filtered, leaf_size, leaf_size, leaf_size * 2.5f);
    if (!cloud_downsampled || cloud_downsampled->empty()) {
        std::cerr << "[ERROR] Downsampled cloud is empty." << std::endl;
        return -1;
    }

    // 3) 坐标变换
    CloudT::Ptr cloud_pcd1(new CloudT);
    pcl::transformPointCloud(*cloud_downsampled, *cloud_pcd1, T.cast<float>());

    // 4) 保存 PCD1
    if (!SavePointCloudBinary(output_pcd1_path, cloud_pcd1)) {
        return -1;
    }

    // 5) 验证开关：读取 TUM，提取 xyz 作为 PCD2
    if (enable_verify) {
        std::vector<TumPose> poses;
        if (!LoadTumFile(tum_file_path, poses)) {
            return -1;
        }

        CloudT::Ptr cloud_pcd2 = TumXYZToPointCloud(poses);
        if (!SavePointCloudBinary(output_pcd2_path, cloud_pcd2)) {
            return -1;
        }
    }

    std::cout << "[INFO] Done." << std::endl;
    return 0;
}