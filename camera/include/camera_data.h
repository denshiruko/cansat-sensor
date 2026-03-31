#pragma once
#pragma pack(push, 1)
struct CameraData {
    bool is_updated;
    bool frame_valid;
    bool red_mask_valid;
    double x;
    double y;
    uint8_t red_mask_percentage;
    size_t frame_width;
    size_t frame_height;
};
#pragma pack(pop)

namespace I2CRegister {
    constexpr uint8_t CAMERA_DATA_START       = 0x00;
    constexpr uint8_t CAMERA_IS_UPDATED       = CAMERA_DATA_START + offsetof(CameraData, is_updated);
    constexpr uint8_t CAMERA_FRAME_VALID      = CAMERA_DATA_START + offsetof(CameraData, frame_valid);
    constexpr uint8_t CAMERA_RED_MASK_VALID   = CAMERA_DATA_START + offsetof(CameraData, red_mask_valid);
    constexpr uint8_t CAMERA_CENTER_X         = CAMERA_DATA_START + offsetof(CameraData, x);
    constexpr uint8_t CAMERA_CENTER_Y         = CAMERA_DATA_START + offsetof(CameraData, y);
    constexpr uint8_t CAMERA_RED_PERCENTAGE   = CAMERA_DATA_START + offsetof(CameraData, red_mask_percentage);
    constexpr uint8_t CAMERA_FRAME_WIDTH      = CAMERA_DATA_START + offsetof(CameraData, frame_width);
    constexpr uint8_t CAMERA_FRAME_HEIGHT     = CAMERA_DATA_START + offsetof(CameraData, frame_height);
    constexpr size_t  CAMERA_DATA_SIZE        = sizeof(CameraData);

    constexpr uint8_t PARAMS_START            = 0x80;
    constexpr uint8_t PARAM_EXPOSURE          = PARAMS_START + 0;
    constexpr uint8_t PARAM_GAIN              = PARAMS_START + 1;
    constexpr uint8_t PARAM_SATURATION        = PARAMS_START + 2;

    constexpr size_t  REGISTER_MAP_SIZE       = 256;
}
