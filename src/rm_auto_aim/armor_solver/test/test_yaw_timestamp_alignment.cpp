#include "armor_solver/armor_yaw_solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>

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

TEST_F(YawTimestampAlignmentTest, angle_cost_stays_finite_for_parallel_edges) {
    // 该向量的归一化点积可能因舍入略大于 1，平行与反向边都应保持有限。
    const Eigen::Vector2d direction(2.0, 3.0);
    EXPECT_NEAR(get_abs_angle(direction, direction), 0.0, 1e-7);
    EXPECT_NEAR(get_abs_angle(direction, -direction), M_PI, 1e-7);
    EXPECT_DOUBLE_EQ(get_abs_angle(Eigen::Vector2d::Zero(), direction), 0.0);

    const std::vector<cv::Point2f> points { { 0.0f, 0.0f },
                                          { 2.0f, 3.0f },
                                          { 5.0f, 1.0f },
                                          { 3.0f, -2.0f } };
    const double cost = get_pts_cost(points, points, 0.0);
    EXPECT_TRUE(std::isfinite(cost));
    EXPECT_NEAR(cost, 0.0, 1e-6);
}

TEST_F(YawTimestampAlignmentTest, double_armor_cost_preserves_adjacent_plate_yaws) {
    auto converter = std::make_shared<CoordConverter>();
    const cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 1348, 0, 804, 0, 1348, 631, 0, 0, 1);
    converter->set_camera_params(camera_matrix, cv::Mat::zeros(1, 5, CV_64F));
    converter->set_gimbal_rpy(Eigen::Vector3d::Zero());
    const Eigen::Quaterniond camera_to_world(-0.5, 0.5, -0.5, 0.5);
    converter->set_world2camera(
        camera_to_world.toRotationMatrix().transpose(),
        Eigen::Vector3d::Zero()
    );

    const double first_yaw = -M_PI / 6.0;
    std::vector<ArmorData> observations;
    for (int i = 0; i < 2; ++i) {
        const double yaw = first_yaw + i * M_PI / 2.0;
        rm_interfaces::msg::Armor armor;
        armor.number = "sentry";
        armor.type = "small";
        armor.pose.position.x = 2.0 - 0.26 * std::cos(yaw);
        armor.pose.position.y = -0.26 * std::sin(yaw);
        ArmorData observation(armor);
        converter->update_projected_points(observation, yaw);
        observation.pix_points = observation.projected_points;
        observations.push_back(observation);
    }

    DoubleArmor cost(observations, first_yaw, converter);
    // acos 在完全重合边附近也可能留下约 1e-8 rad 的舍入误差。
    EXPECT_NEAR(cost(first_yaw), 0.0, 1e-6);
    for (const auto& observation: cost.armor_datas) {
        for (std::size_t i = 0; i < observation.pix_points.size(); ++i) {
            EXPECT_LT(cv::norm(observation.projected_points[i] - observation.pix_points[i]), 1e-4);
        }
    }
    EXPECT_GT(cost(first_yaw + 0.1), cost(first_yaw));
}

TEST_F(YawTimestampAlignmentTest, fits_adjacent_plates_in_either_detection_order) {
    geometry_msgs::msg::TransformStamped optical;
    optical.header.frame_id = "gimbal_link";
    optical.child_frame_id = "camera_optical_frame";
    optical.transform.rotation.x = 0.5;
    optical.transform.rotation.y = -0.5;
    optical.transform.rotation.z = 0.5;
    optical.transform.rotation.w = -0.5;
    ASSERT_TRUE(buffer_->setTransform(optical, "test", true));

    const cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 1348, 0, 804, 0, 1348, 631, 0, 0, 1);
    const cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
    CoordConverter projector;
    projector.set_camera_params(camera_matrix, distortion);
    projector.set_gimbal_rpy(Eigen::Vector3d::Zero());
    const Eigen::Quaterniond camera_to_world(-0.5, 0.5, -0.5, 0.5);
    projector.set_world2camera(
        camera_to_world.toRotationMatrix().transpose(),
        Eigen::Vector3d::Zero()
    );

    for (const int armors_num: { 4, 3 }) {
        const double separation = 2.0 * M_PI / armors_num;
        const double first_yaw = -separation / 2.0;
        auto armors = std::make_shared<rm_interfaces::msg::Armors>();
        for (int i = 0; i < 2; ++i) {
            const double yaw = first_yaw + i * separation;
            rm_interfaces::msg::Armor armor;
            armor.number = armors_num == 3 ? "outpost" : "sentry";
            armor.type = "small";
            armor.pose.position.x = 2.0 - 0.26 * std::cos(yaw);
            armor.pose.position.y = -0.26 * std::sin(yaw);
            armor.pose.orientation.w = 1.0;
            ArmorData data(armor);
            projector.update_projected_points(data, yaw);
            for (std::size_t j = 0; j < armor.image_points.size(); ++j) {
                armor.image_points[j].x = data.projected_points[j].x;
                armor.image_points[j].y = data.projected_points[j].y;
            }
            armors->armors.push_back(armor);
        }

        std_msgs::msg::Header image_header;
        image_header.frame_id = "camera_optical_frame";
        image_header.stamp = rclcpp::Time(10, 0);
        SolveYawPnP yaw_solver(node_);
        yaw_solver.set_camera_params(camera_matrix, distortion);
        for (const bool reverse_order: { false, true }) {
            if (reverse_order) {
                std::reverse(armors->armors.begin(), armors->armors.end());
            }
            yaw_solver
                .solve(armors, image_header, first_yaw, armors->armors.front().number, buffer_);
            for (std::size_t i = 0; i < armors->armors.size(); ++i) {
                const auto& q = armors->armors[i].pose.orientation;
                const double yaw =
                    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                const std::size_t offset = reverse_order ? 1 - i : i;
                EXPECT_NEAR(yaw, first_yaw + offset * separation, 0.002)
                    << "armors_num=" << armors_num << ", reverse_order=" << reverse_order;
            }
        }
    }
}

class YawContinuityTest: public YawTimestampAlignmentTest {
protected:
    /** @brief 为带角点噪声的可见板构造固定相机和独立 TF。 */
    void SetUp() override {
        YawTimestampAlignmentTest::SetUp();
        geometry_msgs::msg::TransformStamped optical;
        optical.header.frame_id = "gimbal_link";
        optical.child_frame_id = "camera_optical_frame";
        optical.transform.rotation.x = 0.5;
        optical.transform.rotation.y = -0.5;
        optical.transform.rotation.z = 0.5;
        optical.transform.rotation.w = -0.5;
        ASSERT_TRUE(buffer_->setTransform(optical, "test", true));

        camera_matrix_ = (cv::Mat_<double>(3, 3) << 1348, 0, 804, 0, 1348, 631, 0, 0, 1);
        distortion_ = cv::Mat::zeros(1, 5, CV_64F);
        projector_.set_camera_params(camera_matrix_, distortion_);
        projector_.set_gimbal_rpy(Eigen::Vector3d::Zero());
        const Eigen::Quaterniond camera_to_world(-0.5, 0.5, -0.5, 0.5);
        projector_.set_world2camera(
            camera_to_world.toRotationMatrix().transpose(),
            Eigen::Vector3d::Zero()
        );
        image_header_.frame_id = "camera_optical_frame";
        image_header_.stamp = rclcpp::Time(10, 0);
    }

    /**
     * @brief 生成包含固定角点噪声和轻微 PnP 朝向误差的模拟可见板。
     * @param yaw 装甲板在 odom 中的真实 yaw，单位 rad。
     * @param armors_num 目标装甲板数量，支持三板和四板模型。
     * @param noise_scale 固定角点噪声的缩放比例，0 表示无噪声。
     * @return 保留原始 PnP 朝向及图像角点的装甲板观测。
     */
    rm_interfaces::msg::Armor make_armor(double yaw, int armors_num, double noise_scale = 1.0) {
        rm_interfaces::msg::Armor armor;
        armor.number = armors_num == 3 ? "outpost" : "sentry";
        armor.type = "small";
        armor.pose.position.x = 2.0 - 0.26 * std::cos(yaw);
        armor.pose.position.y = -0.26 * std::sin(yaw);
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, yaw + 0.05);
        armor.pose.orientation = tf2::toMsg(orientation);
        ArmorData data(armor);
        projector_.update_projected_points(data, yaw);
        const double noise_x[] = { 1.5, -0.8, 0.6, -1.0 };
        const double noise_y[] = { -0.6, 1.0, -0.4, 0.8 };
        for (std::size_t i = 0; i < armor.image_points.size(); ++i) {
            armor.image_points[i].x = data.projected_points[i].x + noise_scale * noise_x[i];
            armor.image_points[i].y = data.projected_points[i].y + noise_scale * noise_y[i];
        }
        return armor;
    }

    /**
     * @brief 拟合相同图像观测并返回首块可见板的 yaw。
     * @param observations 目标坐标系中的可见板观测，按值传递以保留原始输入。
     * @param reference_yaw 当前图像时刻参考板的预测 yaw，单位 rad。
     * @return 首块可见板在 odom 中的拟合 yaw，单位 rad。
     */
    double fit_yaw(std::vector<rm_interfaces::msg::Armor> observations, double reference_yaw) {
        auto armors = std::make_shared<rm_interfaces::msg::Armors>();
        armors->armors = std::move(observations);
        SolveYawPnP solver(node_);
        solver.set_camera_params(camera_matrix_, distortion_);
        solver.solve(armors, image_header_, reference_yaw, armors->armors.front().number, buffer_);
        const auto& q = armors->armors.front().pose.orientation;
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    CoordConverter projector_;
    cv::Mat camera_matrix_;
    cv::Mat distortion_;
    std_msgs::msg::Header image_header_;
};

TEST_F(YawContinuityTest, noisy_fit_is_independent_of_reference_plate_index_and_angle_wrap) {
    for (const int armors_num: { 4, 3 }) {
        const double separation = 2.0 * M_PI / armors_num;
        for (const int visible_count: { 1, 2 }) {
            const double first_yaw = visible_count == 1 ? -0.15 : -separation / 2.0 + 0.12;
            std::vector<rm_interfaces::msg::Armor> observations;
            for (int i = 0; i < visible_count; ++i) {
                observations.push_back(make_armor(first_yaw + i * separation, armors_num));
            }
            const double baseline = fit_yaw(observations, first_yaw - 0.07);
            for (int index = -2 * armors_num; index <= 2 * armors_num; ++index) {
                const double actual = fit_yaw(observations, first_yaw - 0.07 + index * separation);
                EXPECT_NEAR(reduced_angle(actual - baseline), 0.0, 1e-10)
                    << "armors_num=" << armors_num << ", visible_count=" << visible_count
                    << ", reference_index=" << index;
            }
        }
    }
}

TEST_F(YawContinuityTest, adjacent_plate_disappearance_preserves_continuing_plate_yaw) {
    const double separation = M_PI / 2.0;
    const auto continuing = make_armor(0.3, 4, 0.0);
    const auto neighbor = make_armor(0.3 - separation, 4, 0.0);
    const double single_yaw = fit_yaw({ continuing }, 0.3);
    for (int index = 0; index < 4; ++index) {
        const double reference_yaw = 0.3 + index * separation;
        const double double_yaw = fit_yaw({ continuing, neighbor }, reference_yaw);
        EXPECT_NEAR(reduced_angle(double_yaw - single_yaw), 0.0, 0.002)
            << "reference_index=" << index;
    }
}

}  // namespace
}  // namespace qd::auto_aim
