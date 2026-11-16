#include "dental_cv_nodes_cpp/vision.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <filesystem>
#include <iostream>
#include <set>
#include <string>

// Offline photo-only verification. Camera drivers and ROS 2 are not required.
// Usage: aruco_photo_test IMAGE.jpg [OUTPUT.jpg] [DICTIONARY]
// Also accepts original form: aruco_photo_test IMAGE.jpg DICT_5X5_50
int main(int argc, char **argv) {
  if (argc < 2) {
    std::cerr << "Usage: aruco_photo_test IMAGE.jpg [OUTPUT.jpg] [DICT_5X5_50]\n";
    return 2;
  }
  const std::string input = argv[1];
  const std::filesystem::path input_path(input);
  std::string output = (input_path.parent_path() /
    (input_path.stem().string() + "_detected.jpg")).string();
  std::string dictionary = "DICT_5X5_50";
  if (argc >= 3) {
    std::string arg(argv[2]);
    if (arg.rfind("DICT_", 0) == 0) dictionary = arg;
    else output = arg;
  }
  if (argc >= 4) dictionary = argv[3];

  cv::Mat bgr = cv::imread(input, cv::IMREAD_COLOR);
  if (bgr.empty()) {
    std::cerr << "Cannot load image: " << input << '\n';
    return 2;
  }
  try {
    const auto markers = dental_cv::detect_aruco(bgr, dictionary);
    std::set<int> ids;
    for (const auto &m : markers) ids.insert(m.id);
    const bool all_four = ids.count(0) && ids.count(1) && ids.count(2) && ids.count(3);

    cv::Mat annotated = bgr.clone();
    dental_cv::annotate_markers(annotated, markers);
    const std::string label = "ArUco " + dictionary + " | IDs found: " + std::to_string(ids.size()) + "/4";
    cv::rectangle(annotated, cv::Rect(0,0, std::min(annotated.cols,680), 45), cv::Scalar(25,25,25), cv::FILLED);
    cv::putText(annotated, label, cv::Point(12,30),
                cv::FONT_HERSHEY_SIMPLEX, 0.70, all_four ? cv::Scalar(0,255,0) : cv::Scalar(0,180,255), 2);
    const auto parent = std::filesystem::path(output).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    if (!cv::imwrite(output, annotated)) {
      std::cerr << "Could not save annotated image: " << output << '\n';
      return 2;
    }
    std::cout << "ArUco markers decoded: " << markers.size() << " IDs:";
    for (const int id : ids) std::cout << ' ' << id;
    std::cout << "\nall_four_found: " << (all_four ? "true" : "false")
              << "\nAnnotated detection image: " << output << '\n';
    return all_four ? 0 : 1;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
