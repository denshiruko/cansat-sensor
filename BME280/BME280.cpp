#include "BME280.h"

#include "esp_log.h"
// Ref: https://github.com/SWITCHSCIENCE/BME280/blob/master/Arduino/libraries/SSCI_BME280/SSCI_BME280.cpp

BME280::BME280(I2CMaster* master, const uint8_t address): I2CSlave(master, address, "component:BME280"), t_fine(0),
                                                          calib_data_() {}

esp_err_t BME280::set_mode(const uint8_t osrs_t, const uint8_t osrs_p, const uint8_t osrs_h, const uint8_t mode,
                           const uint8_t t_sb, const uint8_t filter) const
{
    const uint8_t ctrl_meas_reg = osrs_t << 5 | osrs_p << 2 | mode;
    const uint8_t config_reg = t_sb << 5 | filter << 2;
    const uint8_t ctrl_hum_reg = osrs_h;

    if (const esp_err_t err = generic_write_register(REG_ctrl_hum, &ctrl_hum_reg, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set control humidity register: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_write_register(REG_ctrl_meas, &ctrl_meas_reg, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set control measurement register: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_write_register(REG_config, &config_reg, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set config register: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}


esp_err_t BME280::read_chip_data()
{
    // Implementation of reading chip data
    return ESP_OK;
}

esp_err_t BME280::read_trim()
{
    uint8_t data[33];
    if (const esp_err_t err = generic_read_register(REG_calib00, data, 24, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read calibration data: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_read_register(REG_calib25, &data[24], 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read calibration data part 2: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_read_register(REG_calib26, &data[25], 8, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read calibration data part 3: %s", esp_err_to_name(err));
        return err;
    }
    calib_data_.dig_T1 = (data[1] << 8) | data[0];
    calib_data_.dig_T2 = (data[3] << 8) | data[2]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_T3 = (data[5] << 8) | data[4]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P1 = (data[7] << 8) | data[6];
    calib_data_.dig_P2 = (data[9] << 8) | data[8]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P3 = (data[11] << 8) | data[10]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P4 = (data[13] << 8) | data[12]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P5 = (data[15] << 8) | data[14]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P6 = (data[17] << 8) | data[16]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P7 = (data[19] << 8) | data[18]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P8 = (data[21] << 8) | data[20]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_P9 = (data[23] << 8) | data[22]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H1 = data[24]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H2 = (data[26] << 8) | data[25]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H3 = data[27]; // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H4 = (data[28] << 4) | (0x0F & data[29]); // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H5 = (data[30] << 4) | ((data[29] >> 4) & 0x0F); // NOLINT(*-narrowing-conversions)
    calib_data_.dig_H6 = data[31]; // NOLINT(*-narrowing-conversions)
    return ESP_OK;
}

esp_err_t BME280::read_humidity(double& humidity) const
{
    uint8_t data[2];
    if (const esp_err_t err = generic_read_register(REG_humidity_msb, data, 2, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read humidity data: %s", esp_err_to_name(err));
        return err;
    }
    const unsigned long int hum_raw = data[0] << 8 | data[1];
    humidity = calibration_humidity(hum_raw) / 1024.0; // NOLINT(*-narrowing-conversions)
    return ESP_OK;
}

esp_err_t BME280::read_pressure(double& pressure) const
{
    uint8_t data[3];
    if (const esp_err_t err = generic_read_register(REG_pressure_msb, data, 3, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read pressure data: %s", esp_err_to_name(err));
        return err;
    }
    const signed long int adc_P = data[0] << 12 | data[1] << 4 | data[2] >> 4;
    pressure = calibration_pressure(adc_P) / 100.0;
    return ESP_OK;
}

esp_err_t BME280::read_temperature(double& temperature)
{
    uint8_t data[3];
    if (const esp_err_t err = generic_read_register(REG_temperature_msb, data, 3, 100); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read temperature data: %s", esp_err_to_name(err));
        return err;
    }
    const signed long int adc_T = data[0] << 12 | data[1] << 4 | data[2] >> 4;
    temperature = calibration_temp(adc_T) / 100.0;
    return ESP_OK;
}

signed long int BME280::calibration_temp(const signed long int adc_T)
{
    const signed long int var1 = (((adc_T >> 3) - (static_cast<signed long int>(calib_data_.dig_T1) << 1)) *
        static_cast<signed long int>(calib_data_.dig_T2)) >> 11;

    const signed long int var2 = (((((adc_T >> 4) - static_cast<signed long int>(calib_data_.dig_T1)) * ((adc_T >> 4) -
            static_cast<signed long int>(calib_data_.dig_T1))) >> 12) *
        static_cast<signed long int>(calib_data_.dig_T3)) >> 14;

    t_fine = var1 + var2;
    const signed long int T = (t_fine * 5 + 128) >> 8;
    return T;
}

unsigned long int BME280::calibration_pressure(const signed long int adc_P) const
{
    signed long int var1 = (static_cast<signed long int>(t_fine) >> 1) - static_cast<signed long int>(64000);
    signed long int var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * static_cast<signed long int>(calib_data_.dig_P6);
    var2 = var2 + ((var1 * static_cast<signed long int>(calib_data_.dig_P5)) << 1);
    var2 = (var2 >> 2) + (static_cast<signed long int>(calib_data_.dig_P4) << 16);
    var1 = (((calib_data_.dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) + ((static_cast<signed long int>(
        calib_data_.dig_P2) * var1) >> 1)) >> 18;
    var1 = ((32768 + var1) * static_cast<signed long int>(calib_data_.dig_P1)) >> 15;
    if (var1 == 0)
    {
        return 0;
    }
    unsigned long int P = (static_cast<unsigned long int>(static_cast<signed long int>(1048576) - adc_P) - (var2 >> 12))
        * 3125;
    if (P < 0x80000000)
    {
        P = (P << 1) / static_cast<unsigned long int>(var1);
    }
    else
    {
        P = P / static_cast<unsigned long int>(var1) * 2;
    }
    var1 = (static_cast<signed long int>(calib_data_.dig_P9) * static_cast<signed long int>(((P >> 3) * (P >> 3)) >>
        13)) >> 12;
    var2 = (static_cast<signed long int>(P >> 2) * static_cast<signed long int>(calib_data_.dig_P8)) >> 13;
    P = static_cast<unsigned long int>(static_cast<signed long int>(P) + ((var1 + var2 + calib_data_.dig_P7) >> 4));
    return P;
}

unsigned long int BME280::calibration_humidity(const signed long int adc_H) const
{
    signed long int v_x1 = t_fine - static_cast<signed long int>(76800);
    v_x1 = (((adc_H << 14) - (static_cast<signed long int>(calib_data_.dig_H4) << 20) -
            static_cast<signed long int>(calib_data_.dig_H5) * v_x1 + static_cast<signed long int>(16384)) >> 15) *
        (((((((v_x1 * static_cast<signed long int>(calib_data_.dig_H6)) >> 10) *
                (((v_x1 * static_cast<signed long int>(calib_data_.dig_H3)) >> 11) +
                    static_cast<signed long int>(32768))) >> 10) + static_cast<signed long int>(2097152)) *
            static_cast<signed long int>(calib_data_.dig_H2) + 8192) >> 14);
    v_x1 = v_x1 - (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * static_cast<signed long int>(calib_data_.dig_H1)) >> 4);
    v_x1 = v_x1 < 0 ? 0 : v_x1;
    v_x1 = v_x1 > 419430400 ? 419430400 : v_x1;
    return static_cast<unsigned long int>(v_x1 >> 12);
}
