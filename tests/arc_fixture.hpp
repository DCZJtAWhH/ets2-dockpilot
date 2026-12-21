#pragma once
#include "check.hpp"
#include <opencv2/imgproc.hpp>
#include <sstream>

inline void paintGreenCorner(cv::Mat& window) {
    cv::ellipse(window, {2200, 1420}, {160, 68}, 0, 0, 90, cv::Scalar(120, 225, 135), 22);
}

inline void checkWindowCorner(const std::string& fields) {
    constexpr std::string_view key = R"("px":[)";
    auto pos = fields.find(key);
    CHECK(pos != fields.npos);
    std::istringstream point(fields.substr(pos + key.size()));
    double x, y;
    char comma;
    CHECK(point >> x >> comma >> y);
    CHECK(comma == ',' && std::abs(x - 2285) < 12 && std::abs(y - 1470) < 8);
}

inline void paintOutline(cv::Mat& image, int x) {
    auto row = [&](int y, int span, int width, int bend) {
        for (int sign : {-1, 1}) {
            cv::Point p{x + sign * span / 2, y};
            cv::line(image, p + cv::Point(-width / 2, sign * bend),
                     p + cv::Point(width / 2, -sign * bend), cv::Scalar::all(230), 2);
        }
    };
    row(60, 90, 16, -2);
    row(140, 120, 22, 3);
    row(183, 136, 26, 4);
}
