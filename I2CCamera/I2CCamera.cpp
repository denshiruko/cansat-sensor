#include "I2CCamera.h"
#include "esp_log.h"
#include "i2c_slave.h"

I2CCamera::I2CCamera(I2CMaster* master, const uint8_t address)
    : I2CSlave(master, address, "component:I2CCamera") {}

esp_err_t I2CCamera::read_camera_data(CameraData& data) const
{
    const esp_err_t err = generic_read_register(I2CRegister::CAMERA_DATA_START,
                                          reinterpret_cast<uint8_t*>(&data),
                                          sizeof(CameraData),
                                          TIMEOUT_MS);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read camera data block: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t I2CCamera::read_chip_data()
{
    return ESP_OK;
}
