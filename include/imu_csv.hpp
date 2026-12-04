#pragma once

#include <sstream>
#include <string>

#include "imu_types.hpp"

inline bool parseImuLine(const std::string& line, ImuSample& sample)
{
    std::stringstream stream(line);
    std::string fields[7];

    for (auto& field : fields) {
        if (!std::getline(stream, field, ',')) {
            return false;
        }
    }

    try {
        sample.timestamp_ns = std::stoll(fields[0]);
        sample.gyro << std::stod(fields[1]), std::stod(fields[2]), std::stod(fields[3]);
        sample.accel << std::stod(fields[4]), std::stod(fields[5]), std::stod(fields[6]);
    } catch (...) {
        return false;
    }

    return true;
}