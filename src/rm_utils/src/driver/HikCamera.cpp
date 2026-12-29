#include "rm_utils/driver/HikCamera.hpp"
#include "rm_utils/driver/hik_sdk_timestamp.hpp"

#include <cmath>

namespace qd::Device {
namespace {

/**
 * @brief 设置手动曝光，只有相机回读的时长可在帧内曝光缺失时用于打戳。
 * @param handle 已打开的相机。
 * @param requested_us 请求曝光（微秒）。
 * @param[out] actual_us 与采集线程共享的回读值，更新期间或无法确认时为零。
 * @return 相机是否接受了曝光设置。
 */
bool apply_exposure(void* handle, double requested_us, std::atomic<double>& actual_us) {
    if (!handle || !std::isfinite(requested_us) || requested_us <= 0.0) {
        return false;
    }
    actual_us.store(0.0);
    // 取流时部分设备不允许再次设置已关闭的自动曝光。
    MVCC_ENUMVALUE mode {};
    const bool fixed = MV_CC_GetEnumValue(handle, "ExposureAuto", &mode) == MV_OK
        && mode.nCurValue == MV_EXPOSURE_AUTO_MODE_OFF;
    const int manual = fixed ? MV_OK : MV_CC_SetEnumValueByString(handle, "ExposureAuto", "Off");
    const int write = manual == MV_OK
        ? MV_CC_SetFloatValue(handle, "ExposureTime", static_cast<float>(requested_us))
        : manual;
    MVCC_FLOATVALUE exposure {};
    const auto read = MV_CC_GetFloatValue(handle, "ExposureTime", &exposure);
    const bool verified = manual == MV_OK && read == MV_OK && std::isfinite(exposure.fCurValue)
        && exposure.fCurValue > 0.0f;
    if (verified) {
        actual_us.store(exposure.fCurValue);
    }
    if (write != MV_OK || !verified || std::abs(exposure.fCurValue - requested_us) > 1.0) {
        FYT_WARN(
            "hik_camera",
            "HIK exposure: requested={} us, readback={} us, manual={}, write={}, read={}",
            requested_us, exposure.fCurValue, manual, write, read
        );
    }
    return write == MV_OK && manual == MV_OK;
}

} // namespace

HikCamera::HikCamera(const Parameters& params): queue_(1), camera_handle_(nullptr), running_(true) {
    FYT_REGISTER_LOGGER("hik_camera", "qd2026-log", INFO);
    this->params_ = params;

    // 创建句柄
    this->camera_handle_ = get_camera_handle(params_);
}

HikCamera::~HikCamera() {
    running_ = false;
    // 等待取图线程退出后再释放句柄，避免线程继续访问已关闭的设备。
    if (daemon_thread_.joinable()) {
        daemon_thread_.join();
    }
    if (camera_handle_ != nullptr) {
        MV_CC_StopGrabbing(camera_handle_);
        MV_CC_CloseDevice(camera_handle_);
        // DestroyHandle 接收句柄本身，只有 CreateHandle 才接收句柄地址。
        MV_CC_DestroyHandle(camera_handle_);
        camera_handle_ = nullptr;
    }
}

void HikCamera::starThread() {
    this->daemon_thread_ = std::thread(&HikCamera::image_callback, this);
}

void HikCamera::image_callback() {
    while (running_) {
        if (this->camera_handle_ == nullptr) {
            std::cout << " camera_handle_ is null!!!" << std::endl;
            return;
        }
        
        cv::Mat img;
        std::chrono::system_clock::time_point timestamp;
        get_img(img, timestamp);
        if (!img.empty()) {
            queue_.push({ img, timestamp });
        }
    }
}

void HikCamera::get_img(cv::Mat& img, std::chrono::system_clock::time_point& timestamp) {
    img.release();
    timestamp = {};
    if (this->camera_handle_ == nullptr) {
        std::cout << " camera_handle_ is null!!!" << std::endl;
        return;
    }

    // 每帧重新初始化，避免 SDK 没填主机戳时沿用上一帧的值。
    out_frame_buffer_ = {};
    const double before_us = exposure_us_.load();
    const auto result = MV_CC_GetImageBuffer(camera_handle_, &out_frame_buffer_, 1000);
    if (result != MV_OK) {
        printf("No image data! nRet [0x%x]\n", result);
        return;
    }

    const auto host_ms = out_frame_buffer_.stFrameInfo.nHostTimeStamp;
    // 帧内曝光对应当前图像。取帧期间若调整了参数，不能把新值套到旧帧上。
    const double frame_us = out_frame_buffer_.stFrameInfo.fExposureTime;
    const double exposure_us = std::isfinite(frame_us) && frame_us > 0.0
        ? frame_us
        : (before_us == exposure_us_.load() ? before_us : 0.0);
    const auto img_time =
        hik_exposure_midpoint(host_ms, exposure_us, std::chrono::system_clock::now());
    if (!img_time) {
        if (!warned_bad_stamp_) {
            FYT_WARN(
                "hik_camera",
                "Invalid HIK timestamp or exposure, skipping frame: host_ms={}, exposure_us={}",
                host_ms,
                exposure_us
            );
            warned_bad_stamp_ = true;
        }
        MV_CC_FreeImageBuffer(camera_handle_, &out_frame_buffer_);
        return;
    }
    warned_bad_stamp_ = false;

    // 存储数据进队列
    cv::Mat dst_img(
        cv::Size(out_frame_buffer_.stFrameInfo.nWidth, out_frame_buffer_.stFrameInfo.nHeight),
        CV_8UC3
    );
    // 像素格式转换
    convert_param.nWidth = out_frame_buffer_.stFrameInfo.nWidth;
    convert_param.nHeight = out_frame_buffer_.stFrameInfo.nHeight;
    // 输入src
    convert_param.enSrcPixelType = out_frame_buffer_.stFrameInfo.enPixelType;
    convert_param.pSrcData = out_frame_buffer_.pBufAddr;
    convert_param.nSrcDataLen = out_frame_buffer_.stFrameInfo.nFrameLen;
    // 输出dst
    convert_param.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
    convert_param.pDstBuffer = dst_img.data; // 输出数据缓冲区
    convert_param.nDstBufferSize =
        out_frame_buffer_.stFrameInfo.nExtendWidth * out_frame_buffer_.stFrameInfo.nExtendHeight * 4
        + 2048;
    // 执行转换
    auto start = std::chrono::high_resolution_clock::now();
    if (this->params_.enable_opencv) {
        // 使用 opencv 进行插值
        auto pixel_type = out_frame_buffer_.stFrameInfo.enPixelType;
        const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
            { PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2BGR },
            { PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2BGR },
            { PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2BGR },
            { PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2BGR }
        };
        dst_img = cv::Mat(
            cv::Size(out_frame_buffer_.stFrameInfo.nWidth, out_frame_buffer_.stFrameInfo.nHeight),
            CV_8U,
            out_frame_buffer_.pBufAddr
        );
        cv::cvtColor(dst_img, dst_img, type_map.at(pixel_type));
    } else {
        nRet = MV_CC_ConvertPixelType(camera_handle_, &convert_param);
    }
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> elapsed = end - start;
    FYT_DEBUG("hik_camera", "Latecy(ConvertPixel) : {:.2f} ms", elapsed.count());
    
    img = dst_img;
    timestamp = *img_time;

    // 释放图像缓存
    MV_CC_FreeImageBuffer(camera_handle_, &out_frame_buffer_);
}

cv::Mat HikCamera::get_cv_img() {
    return this->queue_.pop().img;
}

void HikCamera::read_img(cv::Mat& img, std::chrono::system_clock::time_point& timestamp) {
    CameraData data = this->queue_.pop();
    img = data.img;
    timestamp = data.timestamp;
}

void* HikCamera::get_camera_handle(const Parameters& params) {
    void* handle = nullptr;
    MVCC_STRINGVALUE string_value;

    // 枚举设备
    MV_CC_DEVICE_INFO_LIST device_list;
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);

    // 等待设备连接
    int count = 4;
    while (device_list.nDeviceNum == 0) {
        printf("No camera found! nRet [0x%x]\n", nRet);
        printf("waiting for camera to be connected...\n");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (count-- < 0) {
            return nullptr;
        }

        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    // 查找序列号
    MV_CC_DEVICE_INFO* device_info = device_list.pDeviceInfo[0];
    bool matched = false;
    for (unsigned int i = 0; i < device_list.nDeviceNum; i++) {
        if (!params.enable_DeviceSerialNumber) {
            break;
        }
        auto *device = device_list.pDeviceInfo[i];
        
        // 打开设备
        nRet = MV_CC_CreateHandle(&handle, device);
        if (nRet != MV_OK) {
            printf("CreateHandle failed! nRet [0x%x]\n", nRet);
            continue;
        }
        nRet = MV_CC_OpenDevice(handle);
        if (nRet != MV_OK) {
            printf("OpenDevice failed! nRet [0x%x]\n", nRet);
            MV_CC_CloseDevice(handle);
            MV_CC_DestroyHandle(handle);
            continue;
        }

        // 获取序列号
        MV_CC_GetStringValue(handle, "DeviceSerialNumber", &string_value);
        std::cout << "Found DeviceSerialNumber: " << string_value.chCurValue << std::endl;

        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);

        // 比较序列号
        if (std::string(string_value.chCurValue) == params.device_serial_number) {
            device_info = device;
            std::cout << "Found Target DeviceSerialNumber: " << string_value.chCurValue
                      << std::endl;
            matched = true;
            break;
        }
    }

    if (params.enable_DeviceSerialNumber && !matched) {
        std::cout << "enable_DeviceSerialNumber but matched is false" << std::endl;
        return nullptr;
    }

    // 打开设备
    nRet = MV_CC_CreateHandle(&handle, device_info);
    printf("MV_CC_CreateHandle! nRet [0x%x]\n", nRet);
    if (nRet != MV_OK) {
        printf("CreateHandle failed for target camera! nRet [0x%x]\n", nRet);
        return nullptr;
    }

    nRet = MV_CC_OpenDevice(handle);
    printf("MV_CC_OpenDevice! nRet [0x%x]\n", nRet);
    if (nRet != MV_OK) {
        printf("OpenDevice failed for target camera! nRet [0x%x]\n", nRet);
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
        return nullptr;
    }

    MV_CC_GetStringValue(handle, "DeviceSerialNumber", &string_value);
    std::cout << "Select DeviceSerialNumber: " << string_value.chCurValue << std::endl;
    // 设置相机参数
    set_hik_param(handle, params);
    // 开始取流
    nRet = MV_CC_StartGrabbing(handle);
    printf("MV_CC_StartGrabbing! nRet [0x%x]\n", nRet);
    if (nRet != MV_OK) {
        printf("StartGrabbing failed! nRet [0x%x]\n", nRet);
        MV_CC_StopGrabbing(handle);
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
        return nullptr;
    }

    return handle;
}

void HikCamera::set_hik_param(void* handle, const Parameters& params) {
    if (handle == nullptr) {
        std::cout << " handle is null!!!" << std::endl;
        return;
    }

    // 锁帧
    nRet = MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", params.enable_frame_rate);
    printf("Set AcquisitionFrameRateEnable! nRet [0x%x]\n", nRet);
    // 帧率限制
    nRet = MV_CC_SetFloatValue(handle, "AcquisitionFrameRate", params.frame_rate);
    printf("Set AcquisitionFrameRate! nRet [0x%x]\n", nRet);
    // 增益
    nRet = MV_CC_SetFloatValue(handle, "Gain", params.gain);
    printf("Set Gain! nRet [0x%x]\n", nRet);
    // 像素格式
    nRet = MV_CC_SetEnumValueByString(handle, "PixelFormat", params.pixel_format.c_str());
    printf("Set PixelFormat! nRet [0x%x]\n", nRet);
    // ADC比特深度
    nRet = MV_CC_SetEnumValueByString(handle, "ADCBitDepth", params.adc_bit_depth.c_str());
    printf("Set ADCBitDepth! nRet [0x%x]\n", nRet);
    //设置插值方法
    nRet = MV_CC_SetBayerCvtQuality(handle, params.cvt_quality);
    printf("Set BayerCvtQuality! nRet [0x%x]\n", nRet);
    // 画面水平、垂直翻转
    nRet = MV_CC_SetBoolValue(handle, "ReverseX", params.reverseXY);
    printf("Set ReverseX! nRet [0x%x]\n", nRet);
    nRet = MV_CC_SetBoolValue(handle, "ReverseY", params.reverseXY);
    printf("Set ReverseY! nRet [0x%x]\n", nRet);

    apply_exposure(handle, params.exposure_time, exposure_us_);
}

bool HikCamera::set_exposure_time(double exposure_us) {
    if (!apply_exposure(camera_handle_, exposure_us, exposure_us_)) {
        return false;
    }
    params_.exposure_time = exposure_us;
    return true;
}

void HikCamera::update_camera_setting() {
    set_hik_param(this->camera_handle_, this->params_);
}

} // namespace qd::Device
