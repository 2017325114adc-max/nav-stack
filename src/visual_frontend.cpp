#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

struct CameraFrame {
    std::string timestamp_ns;
    std::string filename;
};

std::vector<CameraFrame> readFrames(const std::string& cam_dir)
{
    std::ifstream file(cam_dir + "/data.csv");
    if (!file.is_open()) {
        throw std::runtime_error("Cannot open " + cam_dir + "/data.csv");
    }

    std::vector<CameraFrame> frames;
    std::string line;
    while (std::getline(file, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line.front() == '#') {
            continue;
        }

        const auto comma = line.find(',');
        if (comma == std::string::npos || comma == 0 || comma + 1 == line.size()) {
            throw std::runtime_error("Invalid camera CSV row: " + line);
        }

        frames.push_back({line.substr(0, comma), line.substr(comma + 1)});
    }
    return frames;
}

cv::Mat readGray(const std::string& cam_dir, const CameraFrame& frame)
{
    const std::string path = cam_dir + "/data/" + frame.filename;
    cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        throw std::runtime_error("Cannot read image: " + path);
    }
    return image;
}

int main(int argc, char* argv[])
{
    if (argc != 5) {
        std::cerr << "Usage: " << argv[0]
                  << " <cam0_dir> <start_index> <frame_count> <output.png>\n";
        return 1;
    }

    try {
        const std::string cam_dir = argv[1];
        const int start_arg = std::stoi(argv[2]);
        const int length_arg = std::stoi(argv[3]);
        if (start_arg < 0 || length_arg < 2) {
            throw std::runtime_error("Use start_index >= 0 and frame_count >= 2");
        }

        const auto frames = readFrames(cam_dir);
        const auto start = static_cast<std::size_t>(start_arg);
        const auto length = static_cast<std::size_t>(length_arg);
        if (start >= frames.size() || length > frames.size() - start) {
            throw std::runtime_error("Requested frames are outside the CSV");
        }

        cv::Mat previous = readGray(cam_dir, frames[start]);
        std::vector<cv::Point2f> points;
        cv::goodFeaturesToTrack(previous, points, 200, 0.01, 10.0);
        const auto initial = points.size();

        cv::Mat trails = cv::Mat::zeros(previous.size(), CV_8UC3);
        cv::Mat snapshot;
        std::size_t snapshot_frame = start;
        std::size_t max_lost = 0;

        std::cout << "frame_index,timestamp_ns,initial,alive,lost_this_frame\n";
        std::cout << start << ',' << frames[start].timestamp_ns
                  << ',' << initial << ',' << initial << ",0\n";

        for (std::size_t offset = 1; offset < length; ++offset) {
            const std::size_t index = start + offset;
            const cv::Mat current = readGray(cam_dir, frames[index]);
            std::vector<cv::Point2f> kept;

            if (!points.empty()) {
                std::vector<cv::Point2f> next;
                std::vector<unsigned char> status;
                std::vector<float> error;
                cv::calcOpticalFlowPyrLK(
                    previous, current, points, next, status, error);

                for (std::size_t j = 0; j < points.size(); ++j) {
                    const auto& p = next[j];
                    if (status[j] && p.x >= 0 && p.x < current.cols
                                  && p.y >= 0 && p.y < current.rows) {
                        cv::line(trails, points[j], p, cv::Scalar(0, 255, 0), 1);
                        kept.push_back(p);
                    }
                }
            }

            const auto lost = points.size() - kept.size();
            points.swap(kept);
            std::cout << index << ',' << frames[index].timestamp_ns
                      << ',' << initial << ',' << points.size()
                      << ',' << lost << '\n';

            // 保存掉点最多的那一帧。并列时保留第一次出现的帧。
            if (offset == 1 || lost > max_lost) {
                max_lost = lost;
                snapshot_frame = index;
                cv::cvtColor(current, snapshot, cv::COLOR_GRAY2BGR);
                cv::add(snapshot, trails, snapshot);
            }

            previous = current;
        }

        if (!cv::imwrite(argv[4], snapshot)) {
            throw std::runtime_error("Cannot write output image");
        }
        std::cerr << "Saved snapshot for frame " << snapshot_frame
                  << ", lost points on that frame: " << max_lost << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }

    return 0;
}