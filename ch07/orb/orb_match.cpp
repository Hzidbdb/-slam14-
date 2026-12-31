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

#include <bits/stdc++.h>
#include <opencv2/core/core.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <chrono>

using namespace std;

int main(int argc,char **argv){
    if(argc != 3){
        cout<<"usage featuretrack: image1 image2"<<endl;
        return 1;
    }
    cv::Mat img1=cv::imread("first.jpg",cv::IMREAD_COLOR);
    cv::Mat img2=cv::imread("second.jpg",cv::IMREAD_COLOR);
    assert(img1.data != nullptr && img2.data !=nullptr);

    std::vector<cv::KeyPoint> keypoints_1,keypoints_2;
    cv::Mat description1,description2;
    cv::Ptr<cv::FeatureDetector> detector = cv::ORB::create();
    cv::Ptr<cv::DescriptorExtractor> descriptor =cv::ORB::create();
    cv::Ptr<cv::DescriptorMatcher> matcaher =cv::DescriptorMatcher::create("BruteForce-Hamming");

    chrono::steady_clock::time_point t1=chrono::steady_clock::now();
    detector->detect(img1,keypoints_1);
    detector->detect(img2,keypoints_2);

    descriptor->compute(img1,keypoints_1,description1);
    descriptor->compute(img1,keypoints_2,description2);
    chrono::steady_clock::time_point t2 =chrono::steady_clock::now();
    chrono::duration<double> time_used= chrono::duration_cast<chrono::duration<double>>(t2-t1);

    cout<<"extract ORB track point ="<<time_used.count()<<"seconds ."<<endl;

    cv::Mat outimg1;
    cv::drawKeypoints(img1,keypoints_1,outimg1,cv::Scalar::all(-1),cv::DrawMatchesFlags::DEFAULT);
    cv::namedWindow("ORB Feature", cv::WINDOW_NORMAL);
    cv::resizeWindow("ORB Feature", 800, 600);
    cv::imshow("ORB Feature",outimg1);

    vector<cv::DMatch> matches;
    t1 = chrono::steady_clock::now();
    matcaher->match(description1,description2,matches);
    t2 = chrono::steady_clock::now();
    time_used = chrono::duration_cast<chrono::duration<double>>(t2-t1);
    cout<<"match ORB Feature time ="<<time_used.count()<<"seconds ."<<endl;


    auto min_max = minmax_element(matches.begin(),matches.end(),
 [](const cv::DMatch &m1,const cv::DMatch &m2){
    return m1.distance <m2.distance;
 }
);

    double min_dist=min_max.first->distance;
    double max_dist=min_max.second->distance;

    printf("-- Max dist : %f \n",max_dist);
    printf("-- Min dist : %f \n",min_dist);

    std::vector<cv::DMatch> good_matches;
    for(int i=0;i<description1.rows;i++){
        if(matches[i].distance <= max(2*min_dist,30.0)){
            good_matches.push_back(matches[i]);
        }
    }

    cv::Mat img_match;
    cv::Mat img_goodmatch;
    cv::drawMatches(img1,keypoints_1,img2,keypoints_2,matches,img_match);
    cv::drawMatches(img1,keypoints_1,img2,keypoints_2,good_matches,img_goodmatch);

    cv::namedWindow("all matches", cv::WINDOW_NORMAL);
    cv::resizeWindow("all matches", 800, 600);
    cv::imshow("all matches",img_match);

    cv::namedWindow("good matches", cv::WINDOW_NORMAL);
    cv::resizeWindow("good matches", 800, 600);
    cv::imshow("good matches",img_goodmatch);
    cv::waitKey(0);

    return 0;
}
