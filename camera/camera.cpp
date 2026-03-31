#include "camera.h"

#include "esp_log.h"

#include "utils.c"

Camera::Camera(): camera_config({}), last_capture_time(0), init_state(ESP_FAIL), pic(nullptr) {}

esp_err_t Camera::init(const camera_config_t& config)
{
    camera_config = config;
    gpio_pullup_en((gpio_num_t)config.pin_sccb_sda);
    gpio_pullup_en((gpio_num_t)config.pin_sccb_scl);
    if (const esp_err_t err = esp_camera_init(&camera_config); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Camera init failed.");
        return err;
    }
    init_state = ESP_OK;
    return ESP_OK;
}

esp_err_t Camera::capture()
{
    if (init_state != ESP_OK)
    {
        ESP_LOGE(TAG, "Camera not initialized.");
        return ESP_ERR_INVALID_STATE;
    }

    // Release image buffer if it exists
    if (pic != nullptr)
    {
        esp_camera_fb_return(pic);
    }

    ESP_LOGD(TAG, "Capturing image...");
    pic = esp_camera_fb_get();
    last_capture_time = get_time_us();

    // use pic->buf to access the image
    ESP_LOGD(TAG, "Picture taken! Its size was: %zu bytes", pic->len);
    return ESP_OK;
}

camera_fb_t* Camera::get_picture() const
{
    return pic;
}
