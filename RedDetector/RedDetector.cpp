#include "RedDetector.h"

#include <stack>

#include "esp_log.h"

struct Point
{
    int x;
    int y;
};

RedDetector::RedDetector() : width(0), height(0), red_pixel_count(0), last_centroid({0, 0, false}) {}

esp_err_t RedDetector::analyze(const camera_fb_t* pic)
{
    if (!pic || !pic->buf)
    {
        ESP_LOGE(TAG, "Invalid picture buffer");
        last_centroid = {0, 0, false};
        return ESP_ERR_INVALID_ARG;
    }

    if (pic->format != PIXFORMAT_YUV422)
    {
        last_centroid = {0, 0, false};
        ESP_LOGE(TAG, "YUV422 format is only supported. Current format: %d", pic->format);
    }

    const camera_fb_t fb_to_process = *pic;

    width = fb_to_process.width;
    height = fb_to_process.height;

    red_pixel_mask.assign(width * height, false);

    red_pixel_count = 0;
    uint32_t sum_x = 0;
    uint32_t sum_y = 0;

    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            uint8_t y_val, u_val, v_val;
            if (getPixelYUV(&fb_to_process, x, y, y_val, u_val, v_val) != ESP_OK)continue;

            if (isRedPixelYUV(y_val, u_val, v_val))
            {
                red_pixel_mask[y * width + x] = true;
                sum_x += x;
                sum_y += y;
                red_pixel_count++;
            }
            else
            {
                red_pixel_mask[y * width + x] = false;
            }
        }
    }

    std::vector labels(width * height, 0);
    int current_label = 1;
    std::vector<int> blob_sizes;
    blob_sizes.push_back(0);

    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            if (const size_t index = y * width + x; red_pixel_mask[index] && labels[index] == 0)
            {
                std::stack<Point> stack;
                stack.push({x, y});
                labels[index] = current_label;
                int current_blob_size = 0;
                while (!stack.empty())
                {
                    auto [point_x, point_y] = stack.top();
                    stack.pop();
                    current_blob_size++;
                    for (int dy = -1; dy <= 1; dy++)
                    {
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            const int nx = point_x + dx;
                            const int ny = point_y + dy;
                            if (nx >= 0 && nx < width && ny >= 0 && ny < height)
                            {
                                if (const size_t neighbor_index = ny * width + nx;
                                    red_pixel_mask[neighbor_index] && labels[neighbor_index] == 0)
                                {
                                    labels[neighbor_index] = current_label;
                                    stack.push({nx, ny});
                                }
                            }
                        }
                    }
                }
                blob_sizes.push_back(current_blob_size);
                current_label++;
            }
        }
    }

    red_pixel_count = 0;
    sum_x = 0;
    sum_y = 0;
    std::vector final_mask(width * height, false);

    for (int label = 1; label < blob_sizes.size(); ++label)
    {
        if (blob_sizes[label] > 50)
        {
            for (int i = 0; i < width * height; ++i)
            {
                if (labels[i] == label)
                {
                    final_mask[i] = true;
                    sum_x += i % width;
                    sum_y += i / width;
                }
            }
            red_pixel_count += blob_sizes[label];
        }
    }

    red_pixel_mask = final_mask;

    if (red_pixel_count > 0)
    {
        last_centroid.x = static_cast<double>(sum_x) / red_pixel_count;
        last_centroid.y = static_cast<double>(sum_y) / red_pixel_count;
        last_centroid.is_valid = true;
    }
    else
    {
        last_centroid = {0, 0, false};
    }
    return ESP_OK;
}

Point2D RedDetector::getCentroid() const
{
    return last_centroid;
}

const std::vector<bool>& RedDetector::getRedPixelMask() const
{
    return red_pixel_mask;
}

size_t RedDetector::getRedPixelCount() const
{
    return red_pixel_count;
}

size_t RedDetector::getFrameWidth() const
{
    return width;
}

size_t RedDetector::getFrameHeight() const
{
    return height;
}

bool RedDetector::isRedPixelYUV(const uint8_t y, const uint8_t u, const uint8_t v)
{
    return y >= y_min && y <= y_max && u >= u_min && u <= u_max && v >= v_min && v <= v_max;
}

esp_err_t RedDetector::getPixelYUV(const camera_fb_t* pic, const int x, const int y, uint8_t& y_val, uint8_t& u_val,
                                   uint8_t& v_val)
{
    if (x < 0 || x >= pic->width || y < 0 || y >= pic->height)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (pic->format == PIXFORMAT_YUV422)
    {
        const uint8_t* p = pic->buf + (y * pic->width + (x & ~1)) * 2;
        y_val = p[(x & 1) * 2];
        u_val = p[1];
        v_val = p[3];
        return ESP_OK;
    }
    return ESP_ERR_NOT_SUPPORTED;
}
