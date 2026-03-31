#pragma once
#include <vector>

#include "camera.h"

struct Point2D
{
    double x;
    double y;
    bool is_valid;
};

class RedDetector
{
public:
    RedDetector();

    static constexpr auto TAG = "component:RedDetector";

    esp_err_t analyze(const camera_fb_t* pic);
    [[nodiscard]] Point2D getCentroid() const;
    [[nodiscard]] const std::vector<bool>& getRedPixelMask() const;
    [[nodiscard]] size_t getRedPixelCount() const;
    [[nodiscard]] size_t getFrameWidth() const;
    [[nodiscard]] size_t getFrameHeight() const;
    static bool isRedPixelYUV(uint8_t y, uint8_t u, uint8_t v);

private:
    static constexpr uint8_t y_min = 70;
    static constexpr uint8_t y_max = 200;
    static constexpr uint8_t u_min = 115;
    static constexpr uint8_t u_max = 140;
    static constexpr uint8_t v_min = 150;
    static constexpr uint8_t v_max = 185;

    size_t width;
    size_t height;
    std::vector<bool> red_pixel_mask;
    size_t red_pixel_count;
    Point2D last_centroid;
    static esp_err_t getPixelYUV(const camera_fb_t* pic, int x, int y, uint8_t& y_val, uint8_t& u_val, uint8_t& v_val);
};
