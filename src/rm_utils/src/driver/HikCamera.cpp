#include "rm_utils/driver/HikCamera.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace qd::Device {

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

    // 获得图像缓存
    MV_FRAME_OUT frame {};
    const int grab_result = MV_CC_GetImageBuffer(camera_handle_, &frame, 1000);
    if (grab_result != MV_OK) {
        printf("No image data! nRet [0x%x]\n", grab_result);
        return;
    }

    // SDK 缓冲区必须在所有失败路径和 OpenCV 异常路径上归还。
    auto release_frame = [this](MV_FRAME_OUT* buffer) {
        MV_CC_FreeImageBuffer(camera_handle_, buffer);
    };
    std::unique_ptr<MV_FRAME_OUT, decltype(release_frame)> frame_guard(&frame, release_frame);
    const auto& info = frame.stFrameInfo;
    using namespace std::chrono;
    const int64_t host_ms = info.nHostTimeStamp;
    const auto now_ms = duration_cast<milliseconds>(system_clock::now().time_since_epoch());
    const double exposure_us = exposure_us_.load();
    const duration<double, std::micro> half_exposure(exposure_us / 2.0);
    // SDK 主机戳精度为毫秒，允许一个刻度的取整误差。检查通过后再转换到纳秒。
    if (host_ms <= 0 || host_ms > now_ms.count() + 1 || !std::isfinite(exposure_us)
        || exposure_us <= 0.0 || milliseconds(host_ms) <= half_exposure) {
        if (!bad_stamp_reported_.exchange(true)) {
            FYT_WARN("hik_camera", "Invalid host stamp {} ms or exposure {} us", host_ms, exposure_us);
        }
        return;
    }
    bad_stamp_reported_.store(false);
    const auto midpoint = system_clock::time_point(milliseconds(host_ms))
        - duration_cast<system_clock::duration>(half_exposure);
    const size_t pixel_count = static_cast<size_t>(info.nWidth) * info.nHeight;
    if (!frame.pBufAddr || pixel_count == 0 || info.nFrameLen == 0
        || pixel_count > std::numeric_limits<unsigned int>::max() / 3)
    {
        FYT_WARN("hik_camera", "Invalid image buffer or dimensions");
        return;
    }

    auto start = std::chrono::high_resolution_clock::now();
    cv::Mat dst_img;
    try {
        // OpenCV 短 Bayer 名称与传感器排列相反；以下映射输出 RGB，兼容旧版 OpenCV。
        const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
            { PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2BGR },
            { PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2BGR },
            { PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2BGR },
            { PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2BGR }
        };
        const auto conversion = type_map.find(info.enPixelType);
        if (params_.enable_opencv && conversion != type_map.end()) {
            if (info.nFrameLen < pixel_count) {
                FYT_WARN("hik_camera", "Truncated Bayer image buffer");
                return;
            }
            cv::Mat raw(info.nHeight, info.nWidth, CV_8UC1, frame.pBufAddr);
            cv::cvtColor(raw, dst_img, conversion->second);
        } else {
            dst_img.create(info.nHeight, info.nWidth, CV_8UC3);
            MV_CC_PIXEL_CONVERT_PARAM convert_param {};
            convert_param.nWidth = info.nWidth;
            convert_param.nHeight = info.nHeight;
            convert_param.enSrcPixelType = info.enPixelType;
            convert_param.pSrcData = frame.pBufAddr;
            convert_param.nSrcDataLen = info.nFrameLen;
            convert_param.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
            convert_param.pDstBuffer = dst_img.data;
            convert_param.nDstBufferSize =
                static_cast<unsigned int>(dst_img.total() * dst_img.elemSize());
            const int convert_result = MV_CC_ConvertPixelType(camera_handle_, &convert_param);
            if (convert_result != MV_OK || convert_param.nDstLen != convert_param.nDstBufferSize) {
                FYT_WARN("hik_camera", "Pixel conversion failed or returned incomplete RGB data: {:#x}",
                         convert_result);
                return;
            }
        }
    } catch (const cv::Exception& e) {
        FYT_WARN("hik_camera", "Pixel conversion failed: {}", e.what());
        return;
    }
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> elapsed = end - start;
    FYT_DEBUG("hik_camera", "Latecy(ConvertPixel) : {:.2f} ms", elapsed.count());
    
    img = dst_img;
    timestamp = midpoint;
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
    MVCC_STRINGVALUE string_value {};

    // 枚举设备
    MV_CC_DEVICE_INFO_LIST device_list {};
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    if (nRet != MV_OK) {
        printf("EnumDevices failed! nRet [0x%x]\n", nRet);
        return nullptr;
    }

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
        if (nRet != MV_OK) {
            return nullptr;
        }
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
        string_value = {};
        const int serial_result = MV_CC_GetStringValue(handle, "DeviceSerialNumber", &string_value);
        std::cout << "Found DeviceSerialNumber: " << string_value.chCurValue << std::endl;

        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);

        // 比较序列号
        if (serial_result == MV_OK
            && std::string(string_value.chCurValue) == params.device_serial_number) {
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

    // 曝光
    if (std::isfinite(params.exposure_time) && params.exposure_time > 0.0
        && params.exposure_time <= std::numeric_limits<float>::max()) {
        nRet = MV_CC_SetFloatValue(handle, "ExposureTime", params.exposure_time);
        if (nRet == MV_OK) {
            exposure_us_.store(params.exposure_time);
        }
    } else {
        nRet = MV_E_PARAMETER;
    }
    printf("Set ExposureTime! nRet [0x%x]\n", nRet);
    // 增益
    nRet = MV_CC_SetFloatValue(handle, "Gain", params.gain);
    printf("Set Gain! nRet [0x%x]\n", nRet);
    // 像素格式
    nRet = MV_CC_SetEnumValueByString(handle, "PixelFormat", params.pixel_format.c_str());
    printf("Set PixelFormat! nRet [0x%x]\n", nRet);
    // 位深与像素格式独立。没有匹配的可写枚举时保留相机当前设置。
    if (!params.adc_bit_depth.empty() && params.adc_bit_depth != "device_default") {
        MV_XML_AccessMode access = AM_Undefined;
        MVCC_ENUMVALUE values {};
        bool found = false;
        if (MV_XML_GetNodeAccessMode(handle, "ADCBitDepth", &access) == MV_OK && access == AM_RW
            && MV_CC_GetEnumValue(handle, "ADCBitDepth", &values) == MV_OK
            && values.nSupportedNum <= MV_MAX_XML_SYMBOLIC_NUM) {
            for (unsigned int i = 0; i < values.nSupportedNum; ++i) {
                MVCC_ENUMENTRY entry {};
                entry.nValue = values.nSupportValue[i];
                if (MV_CC_GetEnumEntrySymbolic(handle, "ADCBitDepth", &entry) == MV_OK
                    && params.adc_bit_depth == entry.chSymbolic) {
                    found = true;
                    break;
                }
            }
        }
        if (!found || MV_CC_SetEnumValueByString(handle, "ADCBitDepth",
                                                params.adc_bit_depth.c_str()) != MV_OK) {
            FYT_WARN("hik_camera", "ADCBitDepth '{}' unavailable, keeping device setting",
                     params.adc_bit_depth);
        }
    }

    // 在像素格式和曝光确定后查询范围，回读的是设定值，实际取帧率需单独统计。
    if (MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", params.enable_frame_rate) != MV_OK) {
        FYT_WARN("hik_camera", "Unable to change frame rate control");
    }
    if (params.enable_frame_rate) {
        MVCC_FLOATVALUE rate {};
        if (MV_CC_GetFloatValue(handle, "AcquisitionFrameRate", &rate) != MV_OK
            || !std::isfinite(rate.fMin) || !std::isfinite(rate.fMax)
            || rate.fMax <= 0 || rate.fMax < rate.fMin
            || !std::isfinite(params.frame_rate) || params.frame_rate <= 0) {
            FYT_WARN("hik_camera", "Invalid frame rate or unavailable bounds, keeping device setting");
        } else {
            const double bounded = std::clamp<double>(params.frame_rate, rate.fMin, rate.fMax);
            if (bounded != params.frame_rate) {
                FYT_WARN("hik_camera", "Requested {} Hz outside SDK limits [{}, {}], using {} Hz",
                         params.frame_rate, rate.fMin, rate.fMax, bounded);
            }
            if (MV_CC_SetFloatValue(handle, "AcquisitionFrameRate", bounded) != MV_OK) {
                FYT_WARN("hik_camera", "Frame rate write rejected");
            }
        }
        bool enabled = false;
        if (MV_CC_GetBoolValue(handle, "AcquisitionFrameRateEnable", &enabled) != MV_OK
            || MV_CC_GetFloatValue(handle, "AcquisitionFrameRate", &rate) != MV_OK || !enabled) {
            FYT_WARN("hik_camera", "Frame rate control could not be verified");
        } else {
            FYT_INFO("hik_camera", "Frame rate requested {} Hz, device setting {} Hz",
                     params.frame_rate, rate.fCurValue);
        }
    }
    //设置插值方法
    nRet = MV_CC_SetBayerCvtQuality(handle, params.cvt_quality);
    printf("Set BayerCvtQuality! nRet [0x%x]\n", nRet);
    // 画面水平、垂直翻转
    nRet = MV_CC_SetBoolValue(handle, "ReverseX", params.reverseXY);
    printf("Set ReverseX! nRet [0x%x]\n", nRet);
    nRet = MV_CC_SetBoolValue(handle, "ReverseY", params.reverseXY);
    printf("Set ReverseY! nRet [0x%x]\n", nRet);
}

void HikCamera::update_camera_setting() {
    set_hik_param(this->camera_handle_, this->params_);
}

} // namespace qd::Device
