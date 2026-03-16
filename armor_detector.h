#pragma once
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>

using namespace std;
using namespace cv;

class ArmorDetector
{
public:
    void pretreatment(const Mat& frame, Mat& red);  // 改为引用传递
    void contoursfind(Mat& frame, const Mat& red);  // frame需要修改，red只读
    void fps(VideoCapture& capture);                // 改为引用传递

private:
    static void onTrackbarSlide(int pos, void* userdata);  // 修正回调函数签名

    int pos = 0;
    int frames = 0;
    VideoCapture* cap_ptr = nullptr;  // 用于在静态回调中访问capture
};