#pragma once

#include "driver/gpio.h"
#include "driver/uart.h"

#include "NMEAParser.h"

class GPS
{
public:
    static constexpr auto TAG = "component:GPS";

    struct GPSData
    {
        bool valid;
        double latitude;
        double longitude;
        gps_date_t date;
        gps_time_t time;
    };

    GPS(uart_port_t uart_num, gpio_num_t tx_pin, gpio_num_t rx_pin);
    ~GPS();

    static constexpr int RX_BUF_SIZE = 1024;

    esp_err_t init();
    bool get_latest_gps_data(GPSData& data) const;

private:
    enum class ubx_ack_status_t
    {
        ACK_RECEIVED,
        NAK_RECEIVED,
        TIMEOUT,
        ERROR
    };

    const gpio_num_t rx_pin;
    const gpio_num_t tx_pin;
    const uart_port_t uart_num;
    SemaphoreHandle_t data_mutex;
    TaskHandle_t gps_task_handle;
    GPSData latest_data;
    NMEAParser parser;

    esp_err_t configure_nmea_output() const;
    void send_ubx_command(uint8_t class_id, uint8_t msg_id, const uint8_t* payload, size_t payload_len) const;
    ubx_ack_status_t await_ubx_ack(uint8_t expected_class_id, uint8_t expected_msg_id,
                                   TickType_t timeout = pdMS_TO_TICKS(1000)) const;
    static void calculate_ubx_checksum(const uint8_t* data, size_t len, uint8_t& ck_a, uint8_t& ck_b);

    static void gps_task_static(void* arg);

    [[noreturn]] void gps_task();
};
