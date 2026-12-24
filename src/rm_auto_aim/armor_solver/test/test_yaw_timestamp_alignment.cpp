#include "armor_solver/armor_yaw_solver.hpp"

#include <cstddef>
#include <cmath>
#include <memory>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

namespace qd::auto_aim {
namespace {

class YawTimestampAlignmentTest : public testing::Test {
protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
        FYT_REGISTER_LOGGER("armor_solver", "/tmp/armor_solver_yaw_tests", ERROR);
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }

    void SetUp() override {
        node_ = std::make_shared<rclcpp::Node>("yaw_timestamp_alignment_test");
        node_->declare_parameter("target_frame", "odom");
        node_->declare_parameter("gimble_frame", "gimbal_link");
        buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        buffer_->setUsingDedicatedThread(true);
        set_gimbal(10, 0.0);
    }

    /**
     * @brief 向独立 TF 缓冲区写入模拟云台姿态。
     * @param seconds ROS 时间，单位 s。
     * @param yaw 云台在 odom 中的 yaw，单位 rad。
     */
    void set_gimbal(int seconds, double yaw) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = "odom";
        transform.header.stamp = rclcpp::Time(seconds, 0);
        transform.child_frame_id = "gimbal_link";
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, yaw);
        transform.transform.rotation = tf2::toMsg(orientation);
        ASSERT_TRUE(buffer_->setTransform(transform, "test", false));
    }

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<tf2_ros::Buffer> buffer_;
};

TEST_F(YawTimestampAlignmentTest, projects_without_yaw_optimization_at_image_time) {
    geometry_msgs::msg::TransformStamped camera;
    camera.header.frame_id = "gimbal_link";
    camera.child_frame_id = "camera_optical_frame";
    camera.transform.translation.y = 0.1;
    camera.transform.rotation.x = 0.5;
    camera.transform.rotation.y = -0.5;
    camera.transform.rotation.z = 0.5;
    camera.transform.rotation.w = -0.5;
    ASSERT_TRUE(buffer_->setTransform(camera, "test", true));
    set_gimbal(11, -M_PI / 3.0);

    std_msgs::msg::Header header;
    header.frame_id = camera.child_frame_id;
    header.stamp = rclcpp::Time(10, 0);
    const cv::Mat k = (cv::Mat_<double>(3, 3) << 1000, 0, 800, 0, 1000, 600, 0, 0, 1);
    SolveYawPnP preview(node_);
    preview.set_camera_params(k, cv::Mat::zeros(1, 5, CV_64F));
    preview.update_camera_transform(header, "odom", *buffer_);
    const auto points = preview.projected_points(Eigen::Vector3d(2, 0, 0), 0.0, "3", "small");
    ASSERT_EQ(points.size(), 4U);
    // 图像时刻相机左移 0.1 m，正前方 2 m 的板心应在主点右侧约 50 px。
    cv::Point2f center(0, 0);
    for (const auto& point: points) {
        center += point * 0.25F;
    }
    EXPECT_NEAR(center.x, 850.0, 1.0);
    EXPECT_NEAR(center.y, 600.0, 1.0);
}

TEST_F(YawTimestampAlignmentTest, uses_image_pose_when_latest_gimbal_moves) {
    geometry_msgs::msg::TransformStamped optical;
    optical.header.frame_id = "gimbal_link";
    optical.child_frame_id = "camera_optical_frame";
    optical.transform.rotation.x = 0.5;
    optical.transform.rotation.y = -0.5;
    optical.transform.rotation.z = 0.5;
    optical.transform.rotation.w = -0.5;
    ASSERT_TRUE(buffer_->setTransform(optical, "test", true));

    const double plate_yaw = 70.0 * M_PI / 180.0;
    auto armors = std::make_shared<rm_interfaces::msg::Armors>();
    rm_interfaces::msg::Armor armor;
    armor.number = "3";
    armor.type = "small";
    armor.pose.position.x = 2.0;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, ANGLE_UP_15, plate_yaw);
    armor.pose.orientation = tf2::toMsg(orientation);

    const cv::Mat camera_matrix =
        (cv::Mat_<double>(3, 3) << 1348, 0, 804, 0, 1348, 631, 0, 0, 1);
    const cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
    CoordConverter projector;
    projector.set_camera_params(camera_matrix, distortion);
    projector.set_gimbal_rpy(Eigen::Vector3d::Zero());
    const Eigen::Quaterniond camera_to_world(-0.5, 0.5, -0.5, 0.5);
    projector.set_world2camera(
        camera_to_world.toRotationMatrix().transpose(), Eigen::Vector3d::Zero());
    ArmorData data(armor);
    projector.update_projected_points(data, plate_yaw);
    for (std::size_t i = 0; i < armor.image_points.size(); ++i) {
        armor.image_points[i].x = data.projected_points[i].x;
        armor.image_points[i].y = data.projected_points[i].y;
    }
    armors->armors.push_back(armor);

    std_msgs::msg::Header image_header;
    image_header.frame_id = "camera_optical_frame";
    image_header.stamp = rclcpp::Time(10, 0);
    SolveYawPnP yaw_solver(node_);
    yaw_solver.set_camera_params(camera_matrix, distortion);
    yaw_solver.solve(armors, image_header, plate_yaw, "3", buffer_);
    const auto baseline_orientation = armors->armors.front().pose.orientation;

    // 图像和目标不变，仅模拟处理期间云台已经转到另一个方向。
    armors->armors.front() = armor;
    set_gimbal(11, -60.0 * M_PI / 180.0);
    yaw_solver.solve(armors, image_header, plate_yaw, "3", buffer_);
    const auto moving_orientation = armors->armors.front().pose.orientation;
    EXPECT_NEAR(moving_orientation.x, baseline_orientation.x, 1e-12);
    EXPECT_NEAR(moving_orientation.y, baseline_orientation.y, 1e-12);
    EXPECT_NEAR(moving_orientation.z, baseline_orientation.z, 1e-12);
    EXPECT_NEAR(moving_orientation.w, baseline_orientation.w, 1e-12);
}

}  // namespace
}  // namespace qd::auto_aim
