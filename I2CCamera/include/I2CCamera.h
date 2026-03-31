#pragma once
#include "i2c_slave.h"
#include "../../camera/include/camera_data.h"

/**
 * @class I2CCamera
 * @brief Class for communicating with the custom camera data I2C slave.
 *
 * This class inherits from I2CSlave and provides specific methods
 * to read the CameraData structure from the slave device.
 */
class I2CCamera final : public I2CSlave
{
public:
    /**
     * @brief Constructor for the I2CCamera class.
     *
     * @param master Pointer to the I2CMaster instance.
     * @param address I2C address of the slave device (default is 0x28).
     */
    explicit I2CCamera(I2CMaster* master, uint8_t address = 0x28);

    /**
     * @brief Reads the entire CameraData block from the slave.
     *
     * @param data Reference to a CameraData struct where the received data will be stored.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t read_camera_data(CameraData& data) const;

    /**
     * @brief Overrides the pure virtual method from the base class.
     *
     * For this device, it simply probes the slave to check if it's responsive.
     *
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t read_chip_data() override;

private:
    static constexpr int TIMEOUT_MS = 100;
};
