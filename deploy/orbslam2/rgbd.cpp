#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <boost/serialization/library_version_type.hpp>

#include "System.h"
#include <cv_bridge/cv_bridge.h>
#include <octomap/OcTree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using CloudMsg = sensor_msgs::msg::PointCloud2;
using Cloud = pcl::PointCloud<pcl::PointXYZRGB>;

class Mapper : public rclcpp::Node
{
public:
    Mapper() : Node("lyo_orbslam2"), tree_(.055)
    {
        vocabulary_ = declare_parameter<std::string>("vocabulary", "");
        directory_ = declare_parameter<std::string>("directory", "");
        if ((!std::filesystem::is_regular_file(vocabulary_) &&
             !std::filesystem::is_regular_file(vocabulary_ + ".bin")) || !std::filesystem::is_directory(directory_))
            throw std::runtime_error("ORB-SLAM2 requires a vocabulary file and an output directory");
        publisher_ = create_publisher<CloudMsg>("/x3_rgbd/cloud_map", rclcpp::QoS(1).transient_local());
        const auto qos = rclcpp::SensorDataQoS().keep_last(4);
        rgb_sub_ = create_subscription<Image>("/x3/rgbd/local/color", qos, [this](Image::ConstSharedPtr m) {
            rgb_ = m;
            process();
        });
        depth_sub_ = create_subscription<Image>("/x3/rgbd/local/depth", qos, [this](Image::ConstSharedPtr m) {
            depth_ = m;
            process();
        });
        info_sub_ = create_subscription<Info>("/x3/rgbd/local/camera_info", qos, [this](Info::ConstSharedPtr m) {
            info_ = m;
            process();
        });
    }

    void save()
    {
        if (engine_)
            engine_->Shutdown();
        if (!map_.empty()) {
            if (pcl::io::savePCDFileBinary((directory_ / "map.pcd").string(), map_) != 0)
                throw std::runtime_error("Error saving PCD");
            if (!tree_.writeBinary((directory_ / "map.bt").string()))
                throw std::runtime_error("Error saving OctoMap");
        }
    }

private:
    static octomap::point3d map_coordinates(const cv::Vec3f &point)
    {
        return {point[2], -point[0], -point[1]};
    }

    void process()
    {
        if (!rgb_ || !depth_ || !info_ || rgb_->header.stamp != depth_->header.stamp ||
            rgb_->header.stamp != info_->header.stamp || rgb_->header.frame_id != depth_->header.frame_id ||
            rgb_->header.frame_id != info_->header.frame_id)
            return;
        const auto stamp = rclcpp::Time(rgb_->header.stamp);
        if (stamp.nanoseconds() <= last_stamp_ || info_->k[0] <= 0 || info_->k[4] <= 0)
            return;
        last_stamp_ = stamp.nanoseconds();
        auto rgb = cv_bridge::toCvShare(rgb_, "bgr8");
        auto raw = cv_bridge::toCvShare(depth_);
        if (raw->image.size() != rgb->image.size() || info_->width != rgb_->width ||
            info_->height != rgb_->height || (raw->image.type() != CV_16UC1 && raw->image.type() != CV_32FC1))
            return;
        cv::Mat depth;
        raw->image.convertTo(depth, CV_32FC1, raw->image.type() == CV_16UC1 ? .001 : 1.);
        if (!engine_) {
            ORB_SLAM2::ORBParameters p{};
            p.maxFrames = 8;
            p.nFeatures = 1000;
            p.nLevels = 8;
            p.iniThFAST = 18;
            p.minThFAST = 6;
            p.scaleFactor = 1.2f;
            p.depthMapFactor = 1.f;
            p.thDepth = 35.f;
            p.fx = info_->k[0]; p.fy = info_->k[4]; p.cx = info_->k[2]; p.cy = info_->k[5];
            p.baseline = .075f * p.fx;  // virtual stereo baseline for RGB-D ORB
            if (info_->d.size() >= 4) {
                p.k1 = info_->d[0]; p.k2 = info_->d[1]; p.p1 = info_->d[2]; p.p2 = info_->d[3];
                p.k3 = info_->d.size() >= 5 ? info_->d[4] : 0.f;
            }
            engine_ = std::make_unique<ORB_SLAM2::System>(vocabulary_, ORB_SLAM2::System::RGBD, p);
        }
        engine_->TrackRGBD(rgb->image, depth, stamp.seconds());
        if (const auto resets = engine_->MapResetCount(); resets != resets_) {
            resets_ = resets;
            map_.clear();
            tree_.clear();
            last_sample_ = 0;
            publish_map(stamp);
        }
        const cv::Mat pose = engine_->GetCurrentPosition();
        if (pose.empty() || engine_->GetTrackingState() != ORB_SLAM2::Tracking::OK ||
            last_stamp_ - last_sample_ < 400000000)
            return;
        last_sample_ = last_stamp_;
        add_cloud(rgb->image, depth, pose, stamp);
    }

    void add_cloud(const cv::Mat &rgb, const cv::Mat &depth, const cv::Mat &camera, rclcpp::Time stamp)
    {
        cv::Matx33f rotation;
        cv::Vec3f offset;
        for (int i = 0; i < 3; ++i) {
            offset[i] = camera.at<float>(i, 3);
            for (int j = 0; j < 3; ++j)
                rotation(i, j) = camera.at<float>(j, i);
        }
        const auto world_origin = -(rotation * offset);
        const double fx = info_->k[0], fy = info_->k[4], cx = info_->k[2], cy = info_->k[5];
        octomap::Pointcloud hits;
        for (int y = 3; y < depth.rows; y += 6) {
            for (int x = 3; x < depth.cols; x += 6) {
                const float z = depth.at<float>(y, x);
                if (!(z >= .20f && z <= 4.f))
                    continue;
                const cv::Vec3f ray((x - cx) * z / fx, (y - cy) * z / fy, z);
                const auto point = map_coordinates(rotation * ray + world_origin);
                if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z()))
                    continue;
                const auto bgr = rgb.at<cv::Vec3b>(y, x);
                pcl::PointXYZRGB sample;
                sample.x = point.x(); sample.y = point.y(); sample.z = point.z();
                sample.r = bgr[2]; sample.g = bgr[1]; sample.b = bgr[0];
                map_.push_back(sample);
                hits.push_back(point);
            }
        }
        if (hits.size() == 0)
            return;
        tree_.insertPointCloud(hits, map_coordinates(world_origin), 4., false, true);
        pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
        voxel.setInputCloud(map_.makeShared());
        voxel.setLeafSize(.04f, .04f, .04f);
        Cloud reduced;
        voxel.filter(reduced);
        map_.swap(reduced);
        publish_map(stamp);
    }

    void publish_map(rclcpp::Time stamp)
    {
        CloudMsg message;
        pcl::toROSMsg(map_, message);
        message.header.frame_id = "lyo_orb_map";
        message.header.stamp = stamp;
        publisher_->publish(message);
    }

    rclcpp::Subscription<Image>::SharedPtr rgb_sub_, depth_sub_;
    rclcpp::Subscription<Info>::SharedPtr info_sub_;
    rclcpp::Publisher<CloudMsg>::SharedPtr publisher_;
    Image::ConstSharedPtr rgb_, depth_;
    Info::ConstSharedPtr info_;
    std::string vocabulary_;
    std::filesystem::path directory_;
    std::unique_ptr<ORB_SLAM2::System> engine_;
    Cloud map_;
    octomap::OcTree tree_;
    unsigned int resets_ = 0;
    int64_t last_stamp_ = 0, last_sample_ = 0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try {
        auto mapper = std::make_shared<Mapper>();
        rclcpp::spin(mapper);
        mapper->save();
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception &error) {
        std::fprintf(stderr, "%s\n", error.what());
        rclcpp::shutdown();
        return 1;
    }
}
