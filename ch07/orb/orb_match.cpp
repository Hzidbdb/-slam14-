/*
 *                        _oo0oo_
 *                       o8888888o
 *                       88" . "88
 *                       (| -_- |)
 *                       0\  =  /0
 *                     ___/`---'\___
 *                   .' \\|     |// '.
 *                  / \\|||  :  |||// \
 *                 / _||||| -:- |||||- \
 *                |   | \\\  - /// |   |
 *                | \_|  ''\---/''  |_/ |
 *                \  .-\__  '-'  ___/-. /
 *              ___'. .'  /--.--\  `. .'___
 *           ."" '<  `.___\_<|>_/___.' >' "".
 *          | | :  `- \`.;`\ _ /`;.`/ - ` : | |
 *          \  \ `_.   \_ __\ /__ _/   .-` /  /
 *      =====`-.____`.___ \_____/___.-`___.-'=====
 *                        `=---='
 *
 *
 *      ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 *
 *            佛祖保佑     永不宕机     永无BUG
 */

#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {
using Clock = std::chrono::steady_clock;

// 已知第二张图向右、向下各移动多少，就可以检验匹配结果。
const cv::Point shift(27, 13);

void make_demo(cv::Mat& img1, cv::Mat& img2) {
    cv::Mat texture(48, 64, CV_8U);
    cv::RNG rng(14);
    rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
    cv::resize(texture, img1, cv::Size(640, 480), 0, 0, cv::INTER_NEAREST);
    cv::rectangle(img1, {185, 185}, {455, 275}, cv::Scalar(255), cv::FILLED);
    cv::putText(img1, "SLAM 14", {206, 249}, cv::FONT_HERSHEY_SIMPLEX, 1.7, cv::Scalar(0), 3);
    img2 = cv::Mat::zeros(img1.size(), img1.type());
    const cv::Rect overlap(0, 0, img1.cols - shift.x, img1.rows - shift.y);
    img1(overlap).copyTo(img2(overlap + shift));
}

void save(const std::string& file, const cv::Mat& image) {
    if (!cv::imwrite(file, image)) throw std::runtime_error("Cannot write " + file);
    std::cout << "Saved " << file << '\n';
}
}  // namespace

int main(int argc, char** argv) try {
    const bool demo = argc > 1 && std::string(argv[1]) == "--demo";
    const int required = demo ? 2 : 3;
    if (argc < required || argc > required + 1) {
        std::cerr << "Usage: orb_match image1 image2 [output_prefix]\n"
                  << "       orb_match --demo [output_prefix]\n";
        return 1;
    }
    const std::string prefix = argc > required ? argv[required] : "orb";
    cv::Mat img1, img2;
    if (demo) {
        make_demo(img1, img2);
    } else {
        img1 = cv::imread(argv[1], cv::IMREAD_COLOR);
        img2 = cv::imread(argv[2], cv::IMREAD_COLOR);
        if (img1.empty() || img2.empty()) {
            std::cerr << "Cannot read " << (img1.empty() ? argv[1] : argv[2]) << '\n';
            return 1;
        }
    }

    std::vector<cv::KeyPoint> keypoints_1, keypoints_2;
    cv::Mat descriptors_1, descriptors_2;
    auto orb = cv::ORB::create();
    auto start = Clock::now();
    orb->detect(img1, keypoints_1);
    orb->detect(img2, keypoints_2);
    orb->compute(img1, keypoints_1, descriptors_1);
    // 第二组关键点在 img2 上找到，描述子也要在 img2 上算！
    orb->compute(img2, keypoints_2, descriptors_2);
    std::cout << "ORB keypoints: " << keypoints_1.size() << ", " << keypoints_2.size()
              << " in " << std::chrono::duration<double>(Clock::now() - start).count() << " s\n";
    if (descriptors_1.empty() || descriptors_2.empty()) {
        std::cerr << "No ORB descriptors in one or both images.\n";
        return 2;
    }

    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<cv::DMatch> matches, good_matches;
    start = Clock::now();
    matcher.match(descriptors_1, descriptors_2, matches);
    std::cout << "Matching: " << std::chrono::duration<double>(Clock::now() - start).count() << " s\n";
    if (matches.empty()) {
        std::cerr << "No matches.\n";
        return 2;
    }
    const auto bounds = std::minmax_element(matches.begin(), matches.end(),
        [](const cv::DMatch& a, const cv::DMatch& b) { return a.distance < b.distance; });
    const float min_dist = bounds.first->distance;
    const float max_dist = bounds.second->distance;
    const float threshold = std::max(2 * min_dist, 30.0f);
    for (const auto& match : matches) {
        if (match.distance <= threshold) good_matches.push_back(match);
    }
    std::cout << "Hamming min/max: " << min_dist << '/' << max_dist
              << ", threshold: " << threshold << ", kept: " << good_matches.size()
              << '/' << matches.size() << '\n';

    cv::Mat view;
    cv::drawKeypoints(img1, keypoints_1, view);
    save(prefix + "-keypoints.png", view);
    cv::drawMatches(img1, keypoints_1, img2, keypoints_2, matches, view);
    save(prefix + "-all.png", view);
    cv::drawMatches(img1, keypoints_1, img2, keypoints_2, good_matches, view);
    save(prefix + "-good.png", view);

    if (demo) {
        std::size_t correct = 0;
        for (const auto& m : good_matches) {
            const auto delta = keypoints_2[m.trainIdx].pt - keypoints_1[m.queryIdx].pt;
            if (cv::norm(delta - cv::Point2f(shift)) < 3.0) ++correct;
        }
        std::cout << "Translation matches within 3 px: " << correct << '/' << good_matches.size() << '\n';
        if (correct < 30 || 2 * correct <= good_matches.size()) return 3;
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
