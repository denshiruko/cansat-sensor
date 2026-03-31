#pragma once
#include "esp_camera.h"

class Camera
{
public:
    Camera();

    static constexpr auto TAG = "component:Camera";

    esp_err_t init(const camera_config_t& config);
    esp_err_t capture();
    [[nodiscard]] camera_fb_t* get_picture() const;

private:
    camera_config_t camera_config;
    int64_t last_capture_time;
    esp_err_t init_state;
    camera_fb_t* pic;
};
