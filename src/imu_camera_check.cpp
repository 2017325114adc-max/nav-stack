#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "imu_csv.hpp"

using Timestamp = std::int64_t;
using Timestamps = std::vector<Timestamp>;

bool isDataLine(const std::string& line)
{
    const auto first = line.find_first_not_of(" \t\r\n");
    return first != std::string::npos && line[first] != '#';
}

Timestamps readImuTimestamps(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("Cannot open IMU CSV: " + path);
    }

    Timestamps timestamps;
    std::size_t invalid_rows = 0;
    std::string line;

    while (std::getline(file, line)) {
        if (!isDataLine(line)) {
            continue;
        }

        ImuSample sample;
        if (parseImuLine(line, sample)) {
            timestamps.push_back(sample.timestamp_ns);
        } else {
            ++invalid_rows;
        }
    }

    if (file.bad()) {
        throw std::runtime_error("Error while reading IMU CSV: " + path);
    }

    std::cout << "Invalid IMU rows: " << invalid_rows << '\n';
    return timestamps;
}

Timestamps readCameraTimestamps(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("Cannot open camera CSV: " + path);
    }

    Timestamps timestamps;
    std::string line;

    while (std::getline(file, line)) {
        if (!isDataLine(line)) {
            continue;
        }

        // cam0/data.csv 的每条记录是 时间戳,图像文件名。
        const auto comma = line.find(',');
        if (comma == std::string::npos) {
            throw std::runtime_error("Camera CSV row has no comma: " + line);
        }

        const std::string timestamp_text = line.substr(0, comma);
        std::size_t parsed = 0;
        const Timestamp stamp = std::stoll(timestamp_text, &parsed);

        if (parsed != timestamp_text.size()) {
            throw std::runtime_error("Invalid camera timestamp: " + timestamp_text);
        }

        timestamps.push_back(stamp);
    }

    if (file.bad()) {
        throw std::runtime_error("Error while reading camera CSV: " + path);
    }

    return timestamps;
}

void checkIncreasing(const Timestamps& timestamps, const std::string& sensor)
{
    if (timestamps.size() < 2) {
        throw std::runtime_error(sensor + ": fewer than two valid timestamps");
    }

    for (std::size_t i = 1; i < timestamps.size(); ++i) {
        if (timestamps[i] <= timestamps[i - 1]) {
            throw std::runtime_error(
                sensor + ": non-increasing timestamp at sample index "
                + std::to_string(i) + " (" + std::to_string(timestamps[i - 1])
                + " -> " + std::to_string(timestamps[i]) + ")");
        }
    }
}

std::size_t countImuInWindow(const Timestamps& imu, Timestamp start, Timestamp end)
{
    const auto left = std::lower_bound(imu.begin(), imu.end(), start);
    const auto right = std::lower_bound(left, imu.end(), end);
    return static_cast<std::size_t>(right - left);
}


void reportImuGap(
    const Timestamps& imu,
    Timestamps::const_iterator first_frame,
    int window_count)
{
    // 编号以任务 3 选出的第一帧为起点，从 0 开始。
    const Timestamp gap_start = first_frame[80];
    const Timestamp middle = first_frame[81];
    const Timestamp gap_end = first_frame[82];

    // 两个区间原本都要有样本，删掉后才会各出现一行差异。
    if (countImuInWindow(imu, gap_start, middle) == 0
        || countImuInWindow(imu, middle, gap_end) == 0) {
        throw std::runtime_error(
            "Gap experiment needs IMU samples in both windows 80 and 81");
    }

    // 复制一份，在副本中删除 [gap_start, gap_end) 内的样本。
    Timestamps imu_with_gap = imu;
    const auto erase_begin = std::lower_bound(
        imu_with_gap.cbegin(), imu_with_gap.cend(), gap_start);
    const auto erase_end = std::lower_bound(
        erase_begin, imu_with_gap.cend(), gap_end);

    imu_with_gap.erase(erase_begin, erase_end);
    const std::size_t removed_samples = imu.size() - imu_with_gap.size();

    int changed_windows = 0;
    std::size_t total_decrease = 0;

    std::cout << "\n========== IMU GAP EXPERIMENT ==========\n";
    std::cout << "window,start_ns,end_ns,before,after\n";

    for (int i = 0; i < window_count; ++i) {
        const Timestamp start = first_frame[i];
        const Timestamp end = first_frame[i + 1];

        const std::size_t before = countImuInWindow(imu, start, end);
        const std::size_t after = countImuInWindow(imu_with_gap, start, end);

        if (before == after) {
            continue;
        }

        std::cout << i << ',' << start << ',' << end
                  << ',' << before << ',' << after << '\n';

        ++changed_windows;
        total_decrease += before - after;
    }

    std::cout << "Changed windows: " << changed_windows << '\n';
    std::cout << "Removed IMU samples: " << removed_samples << '\n';
    std::cout << "Sum of decreases: " << total_decrease << '\n';
}

int main(int argc, char* argv[])
{
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <camera_csv> <imu_csv>\n";
        return 1;
    }

    constexpr int camera_frame_count = 201;
    constexpr int preview_window_count = 5;

    try {
        const Timestamps camera = readCameraTimestamps(argv[1]);
        const Timestamps imu = readImuTimestamps(argv[2]);

        checkIncreasing(camera, "Camera");
        checkIncreasing(imu, "IMU");

        // 从第一帧时间 >= 第一条 IMU 时间的相机帧开始。
        const auto first_frame =
            std::lower_bound(camera.begin(), camera.end(), imu.front());

        // 这个位置是第一帧时间 > 最后一条 IMU 时间的相机帧。
        const auto past_last_frame =
            std::upper_bound(first_frame, camera.end(), imu.back());

        if (past_last_frame - first_frame < camera_frame_count) {
            throw std::runtime_error(
                "Camera and IMU overlap contains fewer than 201 camera frames");
        }

        std::size_t total_imu_count = 0;

        std::cout << "window,start_ns,end_ns,imu_count\n";
        for (int i = 0; i < camera_frame_count - 1; ++i) {
            const Timestamp start = first_frame[i];
            const Timestamp end = first_frame[i + 1];
            const std::size_t count = countImuInWindow(imu, start, end);

            total_imu_count += count;
            if (i < preview_window_count) {
                std::cout << i << ',' << start << ',' << end << ',' << count << '\n';
            }
        }

        std::cout << "Camera frames used: " << camera_frame_count << '\n';
        std::cout << "Windows checked: " << camera_frame_count - 1 << '\n';
        std::cout << "IMU samples in all windows: " << total_imu_count << '\n';
        reportImuGap(imu, first_frame, camera_frame_count - 1);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }

    return 0;
}