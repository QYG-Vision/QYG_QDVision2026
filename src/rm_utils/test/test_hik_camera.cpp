#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rm_utils/driver/HikCamera.hpp"
#include "rm_utils/vision_state_machine.hpp"
#include "gtest/gtest.h"

namespace {

struct FakeSdkState {
    int open_result { MV_OK };
    int start_result { MV_OK };
    std::vector<void*> destroyed_handles;
    std::function<void()> on_start;
    std::int64_t host_ms = 0;
    bool omit_host_stamp = false;
    float frame_exposure_us = 0;
    float exposure_register_us = 0;
    float exposure_limit_us = 100000;
    int exposure_write = MV_OK;
    int exposure_read = MV_OK;
    int exposure_manual = MV_OK;
    bool already_manual = false;
    unsigned int released_frames = 0;
    unsigned char pixels[16] {};
};

FakeSdkState sdk;
int fake_handle;
MV_CC_DEVICE_INFO fake_device {};

class HikCameraTest: public ::testing::Test {
protected:
    /** @brief 复位模拟 SDK，保证测试不打开真实相机。 */
    void SetUp() override {
        sdk = FakeSdkState {};
        params_.exposure_time = 1000.0;
        params_.gain = 1.0;
        params_.frame_rate = 100.0;
        params_.enable_frame_rate = true;
        params_.adc_bit_depth = "ADCBitDepth_8";
        params_.pixel_format = "BayerRG8";
        params_.cvt_quality = 2;
    }

    qd::Device::HikCamera::Parameters params_ {};
};

TEST_F(HikCameraTest, destroys_device_handle_itself_on_normal_shutdown) {
    {
        qd::Device::HikCamera camera(params_);
        EXPECT_TRUE(camera.isValid());
    }
    ASSERT_EQ(sdk.destroyed_handles.size(), 1U);
    EXPECT_EQ(sdk.destroyed_handles.front(), &fake_handle);
}

TEST_F(HikCameraTest, uses_sdk_host_time_and_current_half_exposure) {
    using namespace std::chrono;
    params_.enable_opencv = true;
    params_.exposure_time = 3000.0;
    qd::Device::HikCamera camera(params_);
    sdk.host_ms = 1'700'000'000'000;
    const system_clock::time_point host { milliseconds(sdk.host_ms) };
    system_clock::time_point stamp;
    cv::Mat image;
    camera.get_img(image, stamp);
    ASSERT_FALSE(image.empty());
    EXPECT_EQ(stamp, host - microseconds(1500));
    camera.params_.exposure_time = 35000.0;
    camera.update_camera_setting();
    camera.get_img(image, stamp);
    EXPECT_EQ(stamp, host - microseconds(17500));
    EXPECT_EQ(sdk.released_frames, 2U);
}

TEST_F(HikCameraTest, releases_frame_without_substituting_a_missing_host_timestamp) {
    qd::Device::HikCamera camera(params_);
    cv::Mat image(1, 1, CV_8U);
    auto stamp = std::chrono::system_clock::now();
    camera.get_img(image, stamp);
    EXPECT_TRUE(image.empty());
    EXPECT_EQ(stamp, std::chrono::system_clock::time_point {});
    EXPECT_EQ(sdk.released_frames, 1U);
}

TEST_F(HikCameraTest, prefers_frame_exposure_then_camera_readback_after_clamping) {
    using namespace std::chrono;
    params_.enable_opencv = true;
    params_.exposure_time = 5000.0;
    sdk.exposure_limit_us = 4800.0f;
    sdk.host_ms = 1'700'000'000'000;
    qd::Device::HikCamera camera(params_);
    const system_clock::time_point host { milliseconds(sdk.host_ms) };
    system_clock::time_point stamp;
    cv::Mat image;
    sdk.frame_exposure_us = 3100.0f;
    camera.get_img(image, stamp);
    EXPECT_EQ(stamp, host - microseconds(1550));
    sdk.frame_exposure_us = 0.0f;
    camera.get_img(image, stamp);
    EXPECT_EQ(stamp, host - microseconds(2400));

    sdk.exposure_write = MV_E_HANDLE;
    EXPECT_FALSE(camera.set_exposure_time(35000.0));
    EXPECT_DOUBLE_EQ(camera.params_.exposure_time, 5000.0);
    camera.get_img(image, stamp);
    EXPECT_EQ(stamp, host - microseconds(2400));

    sdk.exposure_write = MV_OK;
    sdk.already_manual = true;
    sdk.exposure_manual = MV_E_HANDLE;
    ASSERT_TRUE(camera.set_exposure_time(2500.0));
    camera.get_img(image, stamp);
    EXPECT_EQ(stamp, host - microseconds(1250));
}

TEST_F(HikCameraTest, rejects_unverified_exposure_and_recovers_with_frame_metadata) {
    using namespace std::chrono;
    params_.enable_opencv = true;
    sdk.host_ms = 1'700'000'000'000;
    sdk.exposure_read = MV_E_HANDLE;
    qd::Device::HikCamera camera(params_);
    system_clock::time_point stamp;
    cv::Mat image;
    camera.get_img(image, stamp);
    EXPECT_TRUE(image.empty());
    sdk.exposure_read = MV_OK;
    sdk.exposure_manual = MV_E_HANDLE;
    EXPECT_FALSE(camera.set_exposure_time(6000.0));
    camera.get_img(image, stamp);
    EXPECT_TRUE(image.empty());
    sdk.frame_exposure_us = 3600.0f;
    camera.get_img(image, stamp);
    EXPECT_FALSE(image.empty());
    EXPECT_EQ(stamp, system_clock::time_point(milliseconds(sdk.host_ms)) - microseconds(1800));
    EXPECT_EQ(sdk.released_frames, 3U);
}

TEST_F(HikCameraTest, never_reuses_the_previous_stamp_and_recovers_on_next_valid_frame) {
    using namespace std::chrono;
    params_.enable_opencv = true;
    params_.exposure_time = 5000.0;
    qd::Device::HikCamera camera(params_);
    sdk.host_ms = 1'700'000'000'000;
    system_clock::time_point stamp;
    cv::Mat image;
    camera.get_img(image, stamp);
    ASSERT_FALSE(image.empty());
    EXPECT_EQ(stamp, system_clock::time_point(milliseconds(sdk.host_ms)) - microseconds(2500));

    sdk.omit_host_stamp = true;
    camera.get_img(image, stamp);
    EXPECT_TRUE(image.empty());
    EXPECT_EQ(stamp, system_clock::time_point {});

    sdk.omit_host_stamp = false;
    sdk.host_ms += 12;
    camera.get_img(image, stamp);
    EXPECT_FALSE(image.empty());
    EXPECT_EQ(stamp, system_clock::time_point(milliseconds(sdk.host_ms)) - microseconds(2500));
    EXPECT_EQ(sdk.released_frames, 3U);
}

TEST_F(HikCameraTest, destroys_probe_and_selected_handles_after_serial_number_match) {
    params_.enable_DeviceSerialNumber = true;
    params_.device_serial_number = "TESTCAM";
    {
        qd::Device::HikCamera camera(params_);
        EXPECT_TRUE(camera.isValid());
    }
    ASSERT_EQ(sdk.destroyed_handles.size(), 2U);
    EXPECT_EQ(sdk.destroyed_handles[0], &fake_handle);
    EXPECT_EQ(sdk.destroyed_handles[1], &fake_handle);
}

TEST_F(HikCameraTest, destroys_probe_handle_when_open_fails) {
    params_.enable_DeviceSerialNumber = true;
    params_.device_serial_number = "TESTCAM";
    sdk.open_result = MV_E_HANDLE;
    qd::Device::HikCamera camera(params_);
    EXPECT_FALSE(camera.isValid());
    ASSERT_EQ(sdk.destroyed_handles.size(), 1U);
    EXPECT_EQ(sdk.destroyed_handles.front(), &fake_handle);
}

TEST_F(HikCameraTest, destroys_selected_handle_when_open_fails) {
    sdk.open_result = MV_E_HANDLE;
    qd::Device::HikCamera camera(params_);
    EXPECT_FALSE(camera.isValid());
    ASSERT_EQ(sdk.destroyed_handles.size(), 1U);
    EXPECT_EQ(sdk.destroyed_handles.front(), &fake_handle);
}

TEST_F(HikCameraTest, destroys_selected_handle_when_start_grabbing_fails) {
    sdk.start_result = MV_E_HANDLE;
    qd::Device::HikCamera camera(params_);
    EXPECT_FALSE(camera.isValid());
    ASSERT_EQ(sdk.destroyed_handles.size(), 1U);
    EXPECT_EQ(sdk.destroyed_handles.front(), &fake_handle);
}

TEST_F(HikCameraTest, stops_initialization_if_context_shuts_down_while_opening_camera) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context);
    options.parameter_overrides({ rclcpp::Parameter("camera_6mm.enable_DeviceSerialNumber", false) }
    );
    auto node = std::make_shared<rclcpp::Node>("test_hik_camera_shutdown", options);
    auto& state_machine = qd::utils::VisionStateMachine::getInstance();
    ASSERT_TRUE(state_machine.initialize(node.get()));
    sdk.on_start = [context]() { context->shutdown("simulate Ctrl+C during camera open"); };

    bool initialized = true;
    EXPECT_NO_THROW(
        initialized = state_machine.initializeCamera(qd::utils::CameraType::CAMERA_NEAR_RANGE)
    );
    EXPECT_FALSE(initialized);
    ASSERT_EQ(sdk.destroyed_handles.size(), 1U);
    EXPECT_EQ(sdk.destroyed_handles.front(), &fake_handle);
    sdk.on_start = {};
}

} // namespace

// 使用与 SDK 头文件相同的 C 接口替身，检查实际传入的句柄并隔离真实硬件。
extern "C" {

int MV_CC_EnumDevices(unsigned int, MV_CC_DEVICE_INFO_LIST* devices) {
    devices->nDeviceNum = 1;
    devices->pDeviceInfo[0] = &fake_device;
    return MV_OK;
}

int MV_CC_CreateHandle(void** handle, const MV_CC_DEVICE_INFO*) {
    *handle = &fake_handle;
    return MV_OK;
}

int MV_CC_OpenDevice(void*, unsigned int, unsigned short) {
    return sdk.open_result;
}

int MV_CC_CloseDevice(void*) {
    return MV_OK;
}

int MV_CC_DestroyHandle(void* handle) {
    sdk.destroyed_handles.push_back(handle);
    return handle == &fake_handle ? MV_OK : MV_E_HANDLE;
}

int MV_CC_GetStringValue(void*, const char*, MVCC_STRINGVALUE* value) {
    std::copy_n("TESTCAM", 8, value->chCurValue);
    return MV_OK;
}

int MV_CC_StartGrabbing(void*) {
    if (sdk.on_start) {
        sdk.on_start();
    }
    return sdk.start_result;
}

int MV_CC_StopGrabbing(void*) {
    return MV_OK;
}

int MV_CC_GetImageBuffer(void*, MV_FRAME_OUT* frame, unsigned int) {
    frame->pBufAddr = sdk.pixels;
    frame->stFrameInfo.nWidth = 4;
    frame->stFrameInfo.nHeight = 4;
    frame->stFrameInfo.enPixelType = PixelType_Gvsp_BayerRG8;
    frame->stFrameInfo.nFrameLen = sizeof(sdk.pixels);
    frame->stFrameInfo.fExposureTime = sdk.frame_exposure_us;
    if (!sdk.omit_host_stamp) {
        frame->stFrameInfo.nHostTimeStamp = sdk.host_ms;
    }
    return MV_OK;
}

int MV_CC_FreeImageBuffer(void*, MV_FRAME_OUT*) {
    ++sdk.released_frames;
    return MV_OK;
}

int MV_CC_SetBoolValue(void*, const char*, bool) {
    return MV_OK;
}

int MV_CC_SetFloatValue(void*, const char* key, float value) {
    if (std::string(key) == "ExposureTime") {
        if (sdk.exposure_write == MV_OK) {
            sdk.exposure_register_us = std::min(value, sdk.exposure_limit_us);
        }
        return sdk.exposure_write;
    }
    return MV_OK;
}

int MV_CC_GetFloatValue(void*, const char*, MVCC_FLOATVALUE* value) {
    value->fCurValue = sdk.exposure_register_us;
    return sdk.exposure_read;
}

int MV_CC_GetEnumValue(void*, const char*, MVCC_ENUMVALUE* value) {
    value->nCurValue = sdk.already_manual
        ? MV_EXPOSURE_AUTO_MODE_OFF : MV_EXPOSURE_AUTO_MODE_CONTINUOUS;
    return MV_OK;
}

int MV_CC_SetEnumValueByString(void*, const char* key, const char*) {
    return std::string(key) == "ExposureAuto" ? sdk.exposure_manual : MV_OK;
}

int MV_CC_SetBayerCvtQuality(void*, unsigned int) {
    return MV_OK;
}

} // extern "C"
