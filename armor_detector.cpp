#include "armor_detector.h"

void ArmorDetector::pretreatment(const Mat& frame, Mat& red)
{
    Mat src, dst;
    vector<Mat>channels;
    split(frame, channels);
    red = channels.at(2);
    dst = red.clone();
    src = red.clone();
    blur(src, src, Size(3, 3));
    Mat lb = red - src;
    red -= 0.4 * lb;
    Mat element = getStructuringElement(MORPH_ELLIPSE, Size(5, 5));
    threshold(red, red, 230, 255, THRESH_BINARY);
    GaussianBlur(red, red, Size(3, 3), 0);
    morphologyEx(red, red, MORPH_OPEN, element);
}

void ArmorDetector::contoursfind(Mat& frame, const Mat& red)
{
    vector<vector<Point>>contours;
    vector<Vec4i>hierachy;

    findContours(red, contours, hierachy, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    vector<RotatedRect>lightbar;
    for (int i = 0; i < contours.size(); i++)
    {
        // 求轮廓面积
        double area = contourArea(contours[i]);
        // 去除较小轮廓&fitEllipse的限制条件
        if (area < 5 || contours[i].size() <= 1)
            continue;
        // 用椭圆拟合区域得到外接矩形

        RotatedRect Light_Rec;
        if (contours[i].size() > 5) //使用前一定要判断是否大于5个点,小于5个点要报错  
        {
            Light_Rec = fitEllipse(contours[i]);
        }

        // 长宽比和轮廓面积比限制
        if (Light_Rec.size.height / Light_Rec.size.height > 5)
            continue;
        // 扩大灯柱的面积
        Light_Rec.size.height *= 1.1;
        Light_Rec.size.height *= 1.1;
        lightbar.push_back(RotatedRect(Light_Rec));
    }

    for (size_t i = 0; i < lightbar.size(); i++)
    {
        for (size_t j = i + 1; (j < lightbar.size()); j++)
        {
            RotatedRect leftLight = lightbar[i];
            RotatedRect rightLight = lightbar[j];


            //角差
            float angleDiff_ = abs(leftLight.angle - rightLight.angle);//思路是控制俩灯条的角度差让他不被车旋转到一定角度产生误识别
            //长度差比率
            float LenDiff_ratio = abs(leftLight.size.height - rightLight.size.height) / max(leftLight.size.height, rightLight.size.height);
            //筛选
            if (angleDiff_ > 5 || LenDiff_ratio > 0.8)
            {
                continue;
            }

            //左右灯条相距距离
            float dis = pow(pow((leftLight.center.x - rightLight.center.x), 2) + pow((leftLight.center.y - rightLight.center.y), 2), 0.5);
            //左右灯条长度的平均值
            float meanLen = (leftLight.size.height + rightLight.size.height) / 2;
            //左右灯条长度差比值
            float lendiff = abs(leftLight.size.height - rightLight.size.height) / meanLen;
            //左右灯条中心点y的差值
            float yDiff = abs(leftLight.center.y - rightLight.center.y);
            //y差比率
            float yDiff_ratio = yDiff / meanLen;
            //左右灯条中心点x的差值
            float xDiff = abs(leftLight.center.x - rightLight.center.x);
            //x差比率
            float xDiff_ratio = xDiff / meanLen;
            //相距距离与灯条长度比值
            float ratio = dis / meanLen;
            //筛选
            if (lendiff > 0.5 ||
                yDiff_ratio > 1.2 ||
                xDiff_ratio > 2 ||
                xDiff_ratio < 0.6 ||
                ratio > 3.5 ||
                ratio < 0.5) {
                continue;
            }
            Point center = Point((leftLight.center.x + rightLight.center.x) / 2, (leftLight.center.y + rightLight.center.y) / 2);
            RotatedRect rect = RotatedRect(center, Size(dis, meanLen), (leftLight.angle + rightLight.angle) / 2);
            Point2f vertices[4];
            rect.points(vertices);//返回矩形的4个顶点
            for (int i = 0; i < 4; i++)
            {
                line(frame, vertices[i], vertices[(i + 1) % 4], Scalar(0, 0, 255), 2, LINE_AA);
            }
        }
    }
}

// 静态回调函数 - 修正签名以匹配OpenCV要求
void ArmorDetector::onTrackbarSlide(int pos, void* userdata)
{
    ArmorDetector* detector = static_cast<ArmorDetector*>(userdata);
    if (detector && detector->cap_ptr)
    {
        detector->cap_ptr->set(CAP_PROP_POS_FRAMES, pos);
    }
}

void ArmorDetector::fps(VideoCapture& capture)
{
    cap_ptr = &capture;  // 保存指针供回调使用
    frames = static_cast<int>(capture.get(CAP_PROP_FRAME_COUNT));

    namedWindow("Armor Detection");
    createTrackbar("Frame", "Armor Detection", &pos, frames, onTrackbarSlide, this);
}