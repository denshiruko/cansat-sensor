#include "BNO055.h"

#include <cmath>

#include "esp_log.h"

static constexpr uint8_t BNO055_OFFSET_REGISTERS = 22;

BNO055::BNO055(I2CMaster* master, const uint8_t address): I2CSlave(master, address, "component:BNO055"), opmode() {}

esp_err_t BNO055::read_chip_data()
{
    // Implementation of reading chip data
    return ESP_OK;
}

esp_err_t BNO055::set_mode(const bno055_opmode_t mode)
{
    opmode = mode;
    if (const esp_err_t err = generic_write_register(BNO055_OPR_MODE_ADDR, reinterpret_cast<const uint8_t*>(&mode), 1,
                                                     TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Set operation mode to %02x", mode);
    return ESP_OK;
}

esp_err_t BNO055::get_mode(bno055_opmode_t& mode) const
{
    if (const esp_err_t err = generic_read_register(BNO055_OPR_MODE_ADDR, reinterpret_cast<uint8_t*>(&mode), 1, TIMEOUT)
        ; err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to get operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Current operation mode is %02x", mode);
    return ESP_OK;
}

esp_err_t BNO055::set_axis_remap(const bno055_axis_remap_config_t remapcode)
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_write_register(BNO055_AXIS_MAP_CONFIG_ADDR,
                                                     reinterpret_cast<const uint8_t*>(&remapcode), 1,
                                                     TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write page ID register: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t BNO055::set_axis_sign(const bno055_axis_remap_sign_t remapsign)
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_write_register(BNO055_AXIS_MAP_SIGN_ADDR,
                                                     reinterpret_cast<const uint8_t*>(&remapsign), 1,
                                                     TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write axis map sign register: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t BNO055::get_rev_info(bno055_rev_info_t& rev_info) const
{
    uint8_t data[6];
    if (const esp_err_t err = generic_read_register(BNO055_ACCEL_REV_ID_ADDR, data, 6, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read revision info: %s", esp_err_to_name(err));
        return err;
    }
    rev_info.accel_rev = data[0];
    rev_info.mag_rev = data[1];
    rev_info.gyro_rev = data[2];
    rev_info.sw_rev = data[4] << 8 | data[3];
    rev_info.bl_rev = data[5];
    ESP_LOGD(TAG, "Revision info: Accel: %d, Mag: %d, Gyro: %d, SW: %d, BL: %d",
             rev_info.accel_rev, rev_info.mag_rev, rev_info.gyro_rev, rev_info.sw_rev, rev_info.bl_rev);
    return ESP_OK;
}

esp_err_t BNO055::get_system_status(uint8_t* system, uint8_t* self_test, uint8_t* error) const
{
    constexpr uint8_t write_data = 0;
    if (const esp_err_t err = generic_write_register(BNO055_PAGE_ID_ADDR, &write_data, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write page ID register: %s", esp_err_to_name(err));
        return err;
    }
    if (system != nullptr)
    {
        if (const esp_err_t err = generic_read_register(BNO055_SYS_STAT_ADDR, system, 1, TIMEOUT); err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to read system status: %s", esp_err_to_name(err));
            return err;
        }
    }
    if (self_test != nullptr)
    {
        if (const esp_err_t err = generic_read_register(BNO055_SELFTEST_RESULT_ADDR, self_test, 1, TIMEOUT); err !=
            ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to read self-test result: %s", esp_err_to_name(err));
            return err;
        }
    }
    if (error != nullptr)
    {
        if (const esp_err_t err = generic_read_register(BNO055_SYS_ERR_ADDR, error, 1, TIMEOUT); err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to read system error: %s", esp_err_to_name(err));
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t BNO055::get_calibration(uint8_t* sys, uint8_t* gyro, uint8_t* accel, uint8_t* mag) const
{
    uint8_t data;
    if (const esp_err_t err = generic_read_register(BNO055_CALIB_STAT_ADDR, &data, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read calibration status: %s", esp_err_to_name(err));
        return err;
    }
    if (sys != nullptr)
    {
        *sys = data >> 6 & 0x03; // Bits 6-7 for system calibration
    }
    if (gyro != nullptr)
    {
        *gyro = data >> 4 & 0x03; // Bits 4-5 for gyro calibration
    }
    if (accel != nullptr)
    {
        *accel = data >> 2 & 0x03; // Bits 2-3 for accelerometer calibration
    }
    if (mag != nullptr)
    {
        *mag = data & 0x03; // Bits 0-1 for magnetometer calibration
    }
    return ESP_OK;
}

vector3d_t BNO055::get_vector(const vector_type_t vector_type) const
{
    vector3d_t xyz = {};
    uint8_t buffer[6];
    uint8_t register_addr = 0;
    int16_t x = 0, y = 0, z = 0;

    switch (vector_type)
    {
    case VECTOR_MAGNETOMETER:
        register_addr = BNO055_MAG_DATA_X_LSB_ADDR;
        break;
    case VECTOR_GYROSCOPE:
        register_addr = BNO055_GYRO_DATA_X_LSB_ADDR;
        break;
    case VECTOR_EULER:
        register_addr = BNO055_EULER_H_LSB_ADDR;
        break;
    case VECTOR_ACCELEROMETER:
        register_addr = BNO055_ACCEL_DATA_X_LSB_ADDR;
        break;
    case VECTOR_LINEAR_ACCEL:
        register_addr = BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR;
        break;
    case VECTOR_GRAVITY:
        register_addr = BNO055_GRAVITY_DATA_X_LSB_ADDR;
        break;
    }
    if (const esp_err_t err = generic_read_register(register_addr, buffer, 6, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read vector data: %s", esp_err_to_name(err));
        return xyz; // Return zero vector on error
    }
    x = buffer[0] | buffer[1] << 8; // NOLINT(*-narrowing-conversions)
    y = buffer[2] | buffer[3] << 8; // NOLINT(*-narrowing-conversions)
    z = buffer[4] | buffer[5] << 8; // NOLINT(*-narrowing-conversions)
    switch (vector_type)
    {
    // 1uT = 16 LSB
    // 1dps = 16 LSB
    // 1 degree = 16 LSB
    case VECTOR_MAGNETOMETER:
    case VECTOR_GYROSCOPE:
    case VECTOR_EULER:
        xyz.x() = static_cast<double>(x) / 16.0; // NOLINT(*-narrowing-conversions)
        xyz.y() = static_cast<double>(y) / 16.0; // NOLINT(*-narrowing-conversions)
        xyz.z() = static_cast<double>(z) / 16.0; // NOLINT(*-narrowing-conversions)
        break;
    // 1m/s^2 = 100 LSB
    case VECTOR_ACCELEROMETER:
    case VECTOR_LINEAR_ACCEL:
    case VECTOR_GRAVITY:
        xyz.x() = static_cast<double>(x) / 100.0; // NOLINT(*-narrowing-conversions)
        xyz.y() = static_cast<double>(y) / 100.0; // NOLINT(*-narrowing-conversions)
        xyz.z() = static_cast<double>(z) / 100.0; // NOLINT(*-narrowing-conversions)
        break;
    }
    return xyz;
}

quaternion_t BNO055::get_quaternion() const
{
    uint8_t buffer[8] = {};
    int16_t w = 0, x = 0, y = 0, z = 0;
    if (const esp_err_t err = generic_read_register(BNO055_QUATERNION_DATA_W_LSB_ADDR, buffer, 8, TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read quaternion data: %s", esp_err_to_name(err));
        return {}; // Return zero quaternion on error
    }
    w = buffer[0] | buffer[1] << 8; // NOLINT(*-narrowing-conversions)
    x = buffer[2] | buffer[3] << 8; // NOLINT(*-narrowing-conversions)
    y = buffer[4] | buffer[5] << 8; // NOLINT(*-narrowing-conversions)
    z = buffer[6] | buffer[7] << 8; // NOLINT(*-narrowing-conversions)
    const quaternion_t quat = {w, x, y, z};
    ESP_LOGD(TAG, "Quaternion: w=%d, x=%d, y=%d, z=%d", quat.w, quat.x, quat.y, quat.z);
    return quat;
}

vector3d_t BNO055::get_euler_from_quaternion() const
{
    auto [w_data, x_data, y_data, z_data] = get_quaternion();
    vector3d_t euler;
    const double w = static_cast<double>(w_data) / 16384.0;
    const double x = static_cast<double>(x_data) / 16384.0;
    const double y = static_cast<double>(y_data) / 16384.0;
    const double z = static_cast<double>(z_data) / 16384.0;
    const double ysqr = y * y;
    const double t0 = +2.0 * (w * x + y * z);
    const double t1 = +1.0 - 2.0 * (x * x + ysqr);
    euler.x() = std::atan2(t0, t1);

    double t2 = +2.0 * (w * y - z * x);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    euler.y() = std::asin(t2);

    const double t3 = +2.0 * (w * z + x * y);
    const double t4 = +1.0 - 2.0 * (ysqr + z * z);
    euler.z() = std::atan2(t3, t4);
    euler.x() *= 180.0 / M_PI;
    euler.y() *= 180.0 / M_PI;
    euler.z() *= 180.0 / M_PI;
    return euler;
}

int8_t BNO055::get_temp() const
{
    int8_t data;
    if (const esp_err_t err = generic_read_register(BNO055_TEMP_ADDR, reinterpret_cast<uint8_t*>(&data), 1, TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read temperature: %s", esp_err_to_name(err));
        return -1; // Return -1 on error
    }
    ESP_LOGD(TAG, "Current temperature is %d°C", data);
    return data;
}

esp_err_t BNO055::get_sensor_offsets(uint8_t* calib_data)
{
    bool is_calibrated;
    if (const esp_err_t err = is_fully_calibrated(is_calibrated); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to check calibration status: %s", esp_err_to_name(err));
        return err;
    }
    if (!is_calibrated)
    {
        ESP_LOGW(TAG, "Sensor is not fully calibrated, cannot get offsets");
        return ESP_ERR_INVALID_STATE;
    }
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_read_register(ACCEL_OFFSET_X_LSB_ADDR, calib_data, BNO055_OFFSET_REGISTERS,
                                                    TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read sensor offsets: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Sensor offsets read successfully");
    return ESP_OK;
}

esp_err_t BNO055::get_sensor_offsets(bno055_offsets_t& offsets)
{
    bool is_calibrated;
    if (const esp_err_t err = is_fully_calibrated(is_calibrated); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to check calibration status: %s", esp_err_to_name(err));
        return err;
    }
    if (!is_calibrated)
    {
        ESP_LOGW(TAG, "Sensor is not fully calibrated, cannot get offsets");
        return ESP_ERR_INVALID_STATE;
    }
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t data[BNO055_OFFSET_REGISTERS];
    if (const esp_err_t err = generic_read_register(ACCEL_OFFSET_X_LSB_ADDR, data, BNO055_OFFSET_REGISTERS, TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read sensor offsets: %s", esp_err_to_name(err));
        return err;
    }
    offsets.accel_offset_x = data[0] | data[1] << 8; // NOLINT(*-narrowing-conversions)
    offsets.accel_offset_y = data[2] | data[3] << 8; // NOLINT(*-narrowing-conversions)
    offsets.accel_offset_z = data[4] | data[5] << 8; // NOLINT(*-narrowing-conversions)

    offsets.mag_offset_x = data[6] | data[7] << 8; // NOLINT(*-narrowing-conversions)
    offsets.mag_offset_y = data[8] | data[9] << 8; // NOLINT(*-narrowing-conversions)
    offsets.mag_offset_z = data[10] | data[11] << 8; // NOLINT(*-narrowing-conversions)

    offsets.gyro_offset_x = data[12] | data[13] << 8; // NOLINT(*-narrowing-conversions)
    offsets.gyro_offset_y = data[14] | data[15] << 8; // NOLINT(*-narrowing-conversions)
    offsets.gyro_offset_z = data[16] | data[17] << 8; // NOLINT(*-narrowing-conversions)

    offsets.accel_rad = data[18] | data[19] << 8; // NOLINT(*-narrowing-conversions)
    offsets.mag_rad = data[20] | data[21] << 8; // NOLINT(*-narrowing-conversions)

    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Sensor offsets read successfully: Accel=(%d, %d, %d), Gyro=(%d, %d, %d), Mag=(%d, %d, %d), "
             "Accel Rad=%d, Mag Rad=%d",
             offsets.accel_offset_x, offsets.accel_offset_y, offsets.accel_offset_z,
             offsets.gyro_offset_x, offsets.gyro_offset_y, offsets.gyro_offset_z,
             offsets.mag_offset_x, offsets.mag_offset_y, offsets.mag_offset_z,
             offsets.accel_rad, offsets.mag_rad);
    return ESP_OK;
}

esp_err_t BNO055::set_sensor_offsets(const uint8_t* calib_data)
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = generic_write_register(ACCEL_OFFSET_X_LSB_ADDR, calib_data, BNO055_OFFSET_REGISTERS,
                                                     TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write sensor offsets: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Sensor offsets set successfully");
    return ESP_OK;
}

esp_err_t BNO055::set_sensor_offsets(const bno055_offsets_t& offsets)
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    uint8_t data[BNO055_OFFSET_REGISTERS];
    data[0] = offsets.accel_offset_x & 0xFF;
    data[1] = offsets.accel_offset_x >> 8 & 0xFF;
    data[2] = offsets.accel_offset_y & 0xFF;
    data[3] = offsets.accel_offset_y >> 8 & 0xFF;
    data[4] = offsets.accel_offset_z & 0xFF;
    data[5] = offsets.accel_offset_z >> 8 & 0xFF;

    data[6] = offsets.mag_offset_x & 0xFF;
    data[7] = offsets.mag_offset_x >> 8 & 0xFF;
    data[8] = offsets.mag_offset_y & 0xFF;
    data[9] = offsets.mag_offset_y >> 8 & 0xFF;
    data[10] = offsets.mag_offset_z & 0xFF;
    data[11] = offsets.mag_offset_z >> 8 & 0xFF;

    data[12] = offsets.gyro_offset_x & 0xFF;
    data[13] = offsets.gyro_offset_x >> 8 & 0xFF;
    data[14] = offsets.gyro_offset_y & 0xFF;
    data[15] = offsets.gyro_offset_y >> 8 & 0xFF;
    data[16] = offsets.gyro_offset_z & 0xFF;
    data[17] = offsets.gyro_offset_z >> 8 & 0xFF;

    data[18] = offsets.accel_rad & 0xFF;
    data[19] = offsets.accel_rad >> 8 & 0xFF;

    data[20] = offsets.mag_rad & 0xFF;
    data[21] = offsets.mag_rad >> 8 & 0xFF;

    if (const esp_err_t err = generic_write_register(ACCEL_OFFSET_X_LSB_ADDR, data, BNO055_OFFSET_REGISTERS, TIMEOUT);
        err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write sensor offsets: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Sensor offsets set successfully: Accel=(%d, %d, %d), Gyro=(%d, %d, %d), Mag=(%d, %d, %d), "
             "Accel Rad=%d, Mag Rad=%d",
             offsets.accel_offset_x, offsets.accel_offset_y, offsets.accel_offset_z,
             offsets.gyro_offset_x, offsets.gyro_offset_y, offsets.gyro_offset_z,
             offsets.mag_offset_x, offsets.mag_offset_y, offsets.mag_offset_z,
             offsets.accel_rad, offsets.mag_rad);
    return ESP_OK;
}


esp_err_t BNO055::is_fully_calibrated(bool& is_calibrated) const
{
    uint8_t system, gyro, accel, mag;
    if (const esp_err_t err = get_calibration(&system, &gyro, &accel, &mag); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to get calibration data: %s", esp_err_to_name(err));
        return err;
    }

    switch (opmode)
    {
    case OP_MODE_ACCONLY:
        is_calibrated = accel == 3;
        break;
    case OP_MODE_MAGONLY:
        is_calibrated = mag == 3;
        break;
    case OP_MODE_GYRONLY:
    case OP_MODE_M4G:
        is_calibrated = gyro == 3;
        break;
    case OP_MODE_ACCMAG:
    case OP_MODE_COMPASS:
        is_calibrated = accel == 3 && mag == 3;
        break;
    case OP_MODE_ACCGYRO:
    case OP_MODE_IMUPLUS:
        is_calibrated = accel == 3 && gyro == 3;
        break;
    case OP_MODE_MAGGYRO:
        is_calibrated = mag == 3 && gyro == 3;
        break;
    default:
        is_calibrated = system == 3 && gyro == 3 && accel == 3 && mag == 3;
    }
    ESP_LOGD(TAG, "Calibration status: System=%d, Gyro=%d, Accel=%d, Mag=%d, Fully Calibrated=%s",
             system, gyro, accel, mag, is_calibrated ? "Yes" : "No");
    return ESP_OK;
}

esp_err_t BNO055::enter_suspend_mode()
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    constexpr uint8_t data = 0x02;
    if (const esp_err_t err = generic_write_register(BNO055_PWR_MODE_ADDR, &data, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to enter suspend mode: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Entered suspend mode");
    return ESP_OK;
}

esp_err_t BNO055::enter_normal_mode()
{
    const bno055_opmode_t modeback = opmode;
    if (const esp_err_t err = set_mode(OP_MODE_CONFIG); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set operation mode to CONFIG: %s", esp_err_to_name(err));
        return err;
    }
    constexpr uint8_t data = 0x00; // Normal mode
    if (const esp_err_t err = generic_write_register(BNO055_PWR_MODE_ADDR, &data, 1, TIMEOUT); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to enter normal mode: %s", esp_err_to_name(err));
        return err;
    }
    if (const esp_err_t err = set_mode(modeback); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to restore operation mode: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Entered normal mode");
    return ESP_OK;
}
