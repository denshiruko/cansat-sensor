#pragma once
#include "i2c_slave.h"

/**
 * @brief Structure to hold BME280 calibration data.
 */
typedef struct
{
    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;
    int8_t dig_H1;
    int16_t dig_H2;
    int8_t dig_H3;
    int16_t dig_H4;
    int16_t dig_H5;
    int8_t dig_H6;
} BME280_calib_data;

/**
 * @class BME280
 * @brief Class for controlling the BME280 sensor via I2C.
 *
 * This class provides methods to initialize, configure, and read data from the BME280 sensor.
 */
class BME280 final : public I2CSlave
{
public:
    /**
     * @brief Constructor for the BME280 class.
     *
     * @param master Pointer to the I2CMaster instance.
     * @param address I2C address of the BME280 sensor (default is 0x76).
     */
    explicit BME280(I2CMaster* master, uint8_t address = 0x76);

    /**
     * @brief Sets the mode and configuration of the BME280 sensor.
     *
     * @param osrs_t Temperature oversampling setting.
     * @param osrs_p Pressure oversampling setting.
     * @param osrs_h Humidity oversampling setting.
     * @param mode Operating mode (sleep, forced, or normal).
     * @param t_sb Standby time setting.
     * @param filter Filter setting.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t set_mode(uint8_t osrs_t, uint8_t osrs_p, uint8_t osrs_h, uint8_t mode, uint8_t t_sb,
                       uint8_t filter) const;

    /**
     * @brief Reads the chip-specific data from the BME280 sensor.
     *
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t read_chip_data() override;

    /**
     * @brief Reads the trim values from the BME280 sensor.
     *
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t read_trim();

    /**
    * @brief Reads the humidity data from the BME280 sensor.
    *
    * @param humidity Reference to store the humidity value.
    * @return ESP_OK on success, error code on failure.
    */
    esp_err_t read_humidity(double& humidity) const;

    /**
    * @brief Reads the pressure data from the BME280 sensor.
    *
    * @param pressure Reference to store the pressure value.
    * @return ESP_OK on success, error code on failure.
    */
    esp_err_t read_pressure(double& pressure) const;

    /**
     * @brief Reads the temperature data from the BME280 sensor.
     *
     * @param temperature Reference to store the temperature value.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t read_temperature(double& temperature);

private:
    /**
     * @brief Calibrates the temperature data.
     *
     * @param adc_T ADC temperature value.
     * @return Calibrated temperature value.
     */
    signed long int calibration_temp(signed long int adc_T);

    /**
     * @brief Calibrates the pressure data.
     *
     * @param adc_P ADC pressure value.
     * @return Calibrated pressure value.
     */
    unsigned long int calibration_pressure(signed long int adc_P) const;

    /**
     * @brief Calibrates the humidity data.
     *
     * @param adc_H ADC humidity value.
     * @return Calibrated humidity value.
     */
    unsigned long int calibration_humidity(signed long int adc_H) const;

    signed long int t_fine; // Temperature compensation variable

    BME280_calib_data calib_data_; // Calibration data structure

    static constexpr uint8_t REG_calib00 = 0x88;
    static constexpr uint8_t REG_calib25 = 0xA1;
    static constexpr uint8_t REG_ID = 0xD0;
    static constexpr uint8_t REG_reset = 0xE0;
    static constexpr uint8_t REG_calib26 = 0xE1;
    static constexpr uint8_t REG_ctrl_hum = 0xF2;
    static constexpr uint8_t REG_status = 0xF3;
    static constexpr uint8_t REG_ctrl_meas = 0xF4;
    static constexpr uint8_t REG_config = 0xF5;
    static constexpr uint8_t REG_pressure_msb = 0xF7;
    static constexpr uint8_t REG_pressure_lsb = 0xF8;
    static constexpr uint8_t REG_pressure_xlsb = 0xF9;
    static constexpr uint8_t REG_temperature_msb = 0xFA;
    static constexpr uint8_t REG_temperature_lsb = 0xFB;
    static constexpr uint8_t REG_temperature_xlsb = 0xFC;
    static constexpr uint8_t REG_humidity_msb = 0xFD;
    static constexpr uint8_t REG_humidity_lsb = 0xFE;

    static constexpr uint8_t TIMEOUT = 10;
};
