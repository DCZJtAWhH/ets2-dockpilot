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
