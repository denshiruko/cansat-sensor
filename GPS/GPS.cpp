#include "GPS.h"

#include <cstring>

#include "esp_log.h"

GPS::GPS(const uart_port_t uart_num, const gpio_num_t tx_pin, const gpio_num_t rx_pin): rx_pin(rx_pin), tx_pin(tx_pin),
    uart_num(uart_num), data_mutex(nullptr), gps_task_handle(nullptr), latest_data{} {}

GPS::~GPS()
{
    if (gps_task_handle != nullptr)
    {
        vTaskDelete(gps_task_handle);
    }
    uart_driver_delete(uart_num);
    if (data_mutex != nullptr)
    {
        vSemaphoreDelete(data_mutex);
    }
}

esp_err_t GPS::init()
{
    constexpr uart_config_t uart_config = {
        .baud_rate = 38400,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    if (const esp_err_t err = uart_driver_install(uart_num, RX_BUF_SIZE * 2, 0, 0, nullptr, 0); err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_driver_install failed with error: %s (0x%x)", esp_err_to_name(err), err);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "UART driver installed.");
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    if (configure_nmea_output() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure NEO-M9N NMEA output. GPS may not function as expected.");
        // Continue initialization but log the error. Alternatively, return ESP_FAIL here.
    }

    data_mutex = xSemaphoreCreateMutex();
    if (data_mutex == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create data mutex");
        return ESP_FAIL;
    }
    if (xTaskCreate(gps_task_static, "gps_task", 4096, this, 5, &gps_task_handle) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create GPS task");
        vSemaphoreDelete(data_mutex);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "GPS initialized successfully.");
    return ESP_OK;
}

bool GPS::get_latest_gps_data(GPSData& data) const
{
    bool success = false;
    if (xSemaphoreTake(data_mutex, portMAX_DELAY) == pdTRUE)
    {
        if (latest_data.valid)
        {
            data = latest_data;
            success = true;
        }
        xSemaphoreGive(data_mutex);
    }
    return success;
}

void GPS::gps_task_static(void* arg)
{
    static_cast<GPS*>(arg)->gps_task();
}

// ReSharper disable once CppDFAUnreachableFunctionCall
void GPS::gps_task()
{
    auto* data = static_cast<char*>(malloc(RX_BUF_SIZE + 1));
    ESP_LOGI(TAG, "GPS task started.");

    while (true)
    {
        const int rxBytes = uart_read_bytes(uart_num, data, RX_BUF_SIZE, pdMS_TO_TICKS(100));
        if (rxBytes <= 0) continue;
        int sentence_start = 0;
        for (int i = 0; i < rxBytes; i++)
        {
            if (!parser.encode(data[i])) continue;

            const NMEA_t nmea_data = parser.get_nmea_data();
            if (!nmea_data.valid) continue;
            if (NMEAParser::is_same_sentence(nmea_data.sentence_type, "GGA") || NMEAParser::is_same_sentence(
                nmea_data.sentence_type, "RMC") || NMEAParser::is_same_sentence(nmea_data.sentence_type, "GSA"))
            {
                // Copy data[0] to data[i] into a new string, and add a null terminator at data[i+1].
                char nmea_sentence[RX_BUF_SIZE + 1] = {};
                const int sentence_len = i - sentence_start + 1;
                strncpy(nmea_sentence, data + sentence_start, sentence_len);
                nmea_sentence[sentence_len] = '\0';
                // Remove (CR|LF|CRLF) at the end of the string
                size_t nmea_len = strlen(nmea_sentence);
                while (nmea_len > 0 && (nmea_sentence[nmea_len - 1] == '\r' || nmea_sentence[nmea_len - 1] == '\n'))
                {
                    nmea_sentence[--nmea_len] = '\0';
                }
                ESP_LOGI(TAG, "Received NMEA sentence: Type: %s, Sentence: %s",
                         nmea_data.sentence_type, nmea_sentence);
            }
            sentence_start = i + 1;
            if (NMEAParser::is_same_sentence(nmea_data.sentence_type, "RMC") && nmea_data.gps_data.is_valid)
            {
                if (xSemaphoreTake(data_mutex, portMAX_DELAY) == pdTRUE)
                {
                    latest_data.valid = true;
                    latest_data.latitude = nmea_data.gps_data.latitude;
                    latest_data.longitude = nmea_data.gps_data.longitude;
                    latest_data.date = nmea_data.gps_data.date;
                    latest_data.time = nmea_data.gps_data.time;
                    xSemaphoreGive(data_mutex);
                    ESP_LOGD(TAG, "Latest GPS data updated: Lat: %.6f, Lon: %.6f", latest_data.latitude,
                             latest_data.longitude);
                }
            }
        }
    }
}

esp_err_t GPS::configure_nmea_output() const
{
    ESP_LOGI(TAG, "Configuring NEO-M9N to output only GGA and RMC sentences...");

    // UBX-CFG-VALSET payload to enable GGA, RMC and disable GLL, GSA, GSV, VTG on UART1
    const uint8_t ubx_payload_config_nmea[] = {
        // Header: Version (0x00), Layers (0x01: RAM), Reserved (0x0000)
        0x00, 0x01, 0x00, 0x00,
        // Key ID: CFG-MSGOUT-NMEA_ID_GGA_UART1 (0x209100bb), Value: 1 (enable)
        0xbb, 0x00, 0x91, 0x20, 0x01,
        // Key ID: CFG-MSGOUT-NMEA_ID_GLL_UART1 (0x209100ca), Value: 0 (disable)
        0xca, 0x00, 0x91, 0x20, 0x00,
        // Key ID: CFG-MSGOUT-NMEA_ID_GSA_UART1 (0x209100c0), Value: 0 (disable)
        0xc0, 0x00, 0x91, 0x20, 0x00,
        // Key ID: CFG-MSGOUT-NMEA_ID_GSV_UART1 (0x209100c5), Value: 0 (disable)
        0xc5, 0x00, 0x91, 0x20, 0x00,
        // Key ID: CFG-MSGOUT-NMEA_ID_RMC_UART1 (0x209100ac), Value: 1 (enable)
        0xac, 0x00, 0x91, 0x20, 0x01,
        // Key ID: CFG-MSGOUT-NMEA_ID_VTG_UART1 (0x209100b1), Value: 0 (disable)
        0xb1, 0x00, 0x91, 0x20, 0x00,
        // Key ID: CFG-RATE-MEAS (0x30210001), Value: 200 (5Hz)
        0x01, 0x00, 0x21, 0x30, 0xc8, 0x00,
        // Key ID: CFG-RATE-NAV (0x30210002), Value: 1 (5Hz)
        0x02, 0x00, 0x21, 0x30, 0x01, 0x00,
        // Key ID: CFG-NAVSPG-DYNMODEL (0x20110021), Value: 3 (Pedestrian)
        0x21, 0x00, 0x11, 0x20, 0x03
    };

    // Send the UBX-CFG-VALSET command (Class 0x06, ID 0x8A)
    send_ubx_command(0x06, 0x8A, ubx_payload_config_nmea, sizeof(ubx_payload_config_nmea));

    // Wait for ACK/NAK response
    switch (await_ubx_ack(0x06, 0x8A, 1500))
    {
    case ubx_ack_status_t::ACK_RECEIVED:
        ESP_LOGI(TAG, "NEO-M9N configuration successful (ACK Received).");
        return ESP_OK;
    case ubx_ack_status_t::NAK_RECEIVED:
        ESP_LOGE(TAG, "NEO-M9N configuration rejected (NAK Received).");
        return ESP_FAIL;
    case ubx_ack_status_t::TIMEOUT:
        ESP_LOGE(TAG, "NEO-M9N configuration command timed out. Check wiring and baud rate.");
        return ESP_FAIL;
    case ubx_ack_status_t::ERROR:
    default:
        ESP_LOGE(TAG, "An error occurred while waiting for NEO-M9N ACK.");
        return ESP_FAIL;
    }
}

void GPS::calculate_ubx_checksum(const uint8_t* data, const size_t len, uint8_t& ck_a, uint8_t& ck_b)
{
    ck_a = 0;
    ck_b = 0;
    for (uint16_t i = 0; i < len; i++)
    {
        ck_a = ck_a + data[i];
        ck_b = ck_b + ck_a;
    }
}

void GPS::send_ubx_command(const uint8_t class_id, const uint8_t msg_id, const uint8_t* payload,
                           const size_t payload_len) const
{
    const uint16_t total_len = 8 + payload_len;
    auto* tx_buffer = static_cast<uint8_t*>(malloc(total_len));
    if (tx_buffer == nullptr)
    {
        ESP_LOGE(TAG, "Failed to allocate memory for UBX command");
        return;
    }

    tx_buffer[0] = 0xB5; // Preamble 1
    tx_buffer[1] = 0x62; // Preamble 2
    tx_buffer[2] = class_id;
    tx_buffer[3] = msg_id;
    tx_buffer[4] = payload_len & 0xFF;
    tx_buffer[5] = (payload_len >> 8) & 0xFF;

    if (payload != nullptr && payload_len > 0)
    {
        memcpy(&tx_buffer[6], payload, payload_len);
    }

    uint8_t ck_a, ck_b;
    calculate_ubx_checksum(&tx_buffer[2], payload_len + 4, ck_a, ck_b);
    tx_buffer[total_len - 2] = ck_a;
    tx_buffer[total_len - 1] = ck_b;

    uart_write_bytes(uart_num, tx_buffer, total_len);
    free(tx_buffer);
}

GPS::ubx_ack_status_t GPS::await_ubx_ack(const uint8_t expected_class_id, const uint8_t expected_msg_id,
                                         const TickType_t timeout) const
{
    uint8_t rx_byte;
    const TickType_t start_time = xTaskGetTickCount();

    enum parse_state_t
    {
        STATE_SYNC1, STATE_SYNC2, STATE_CLASS, STATE_ID,
        STATE_LEN1, STATE_LEN2, STATE_PAYLOAD, STATE_CK_A, STATE_CK_B
    };

    parse_state_t state = STATE_SYNC1;
    uint16_t payload_len = 0;
    uint16_t payload_idx = 0;
    uint8_t msg_class = 0, msg_id = 0;
    uint8_t ck_a = 0, ck_b = 0;
    uint8_t received_ck_a = 0, received_ck_b = 0;
    uint8_t payload_buffer[7]; // ACK/NAK payload is 2 bytes, 8 is safe

    while (xTaskGetTickCount() - start_time < timeout)
    {
        if (uart_read_bytes(uart_num, &rx_byte, 1, pdMS_TO_TICKS(20)) > 0)
        {
            switch (state)
            {
            case STATE_SYNC1:
                if (rx_byte == 0xB5) state = STATE_SYNC2;
                break;
            case STATE_SYNC2:
                state = (rx_byte == 0x62) ? STATE_CLASS : STATE_SYNC1;
                break;
            case STATE_CLASS:
                msg_class = rx_byte;
                state = STATE_ID;
                break;
            case STATE_ID:
                msg_id = rx_byte;
                state = STATE_LEN1;
                break;
            case STATE_LEN1:
                payload_len = rx_byte;
                state = STATE_LEN2;
                break;
            case STATE_LEN2:
                payload_len |= static_cast<uint16_t>(rx_byte) << 8;
                if (payload_len > sizeof(payload_buffer))
                {
                    state = STATE_SYNC1;
                    break;
                }
                payload_idx = 0;
                state = (payload_len > 0) ? STATE_PAYLOAD : STATE_CK_A;
                break;
            case STATE_PAYLOAD:
                if (payload_idx < payload_len)
                {
                    payload_buffer[payload_idx++] = rx_byte;
                }
                if (payload_idx == payload_len)
                {
                    state = STATE_CK_A;
                }
                break;
            case STATE_CK_A:
                received_ck_a = rx_byte;
                state = STATE_CK_B;
                break;
            case STATE_CK_B:
                {
                    received_ck_b = rx_byte;

                    uint8_t temp_buf[8]; // Class(1)+ID(1)+Len(2)+Payload(max 8)
                    temp_buf[0] = msg_class;
                    temp_buf[1] = msg_id;
                    temp_buf[2] = payload_len & 0xFF;
                    temp_buf[3] = (payload_len >> 8) & 0xFF;
                    if (payload_len > 0)
                    {
                        memcpy(&temp_buf[4], payload_buffer, payload_len);
                    }
                    calculate_ubx_checksum(temp_buf, payload_len + 4, ck_a, ck_b);

                    if (ck_a == received_ck_a && ck_b == received_ck_b)
                    {
                        if (msg_class == 0x05 && payload_len == 2) // It's an ACK/NAK message
                        {
                            if (payload_buffer[0] == expected_class_id && payload_buffer[1] == expected_msg_id)
                            {
                                return (msg_id == 0x01)
                                           ? ubx_ack_status_t::ACK_RECEIVED
                                           : ubx_ack_status_t::NAK_RECEIVED;
                            }
                        }
                    }
                    state = STATE_SYNC1;
                    break;
                }
            }
        }
    }
    return ubx_ack_status_t::TIMEOUT;
}
