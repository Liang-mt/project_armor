#include "armor_detector.h"

int main()
{
    ArmorDetector armor;

    VideoCapture capture("../video/1.avi");
    if (!capture.isOpened())
    {
        cerr << "Error: Cannot open video file!" << endl;
        return -1;
    }

    armor.fps(capture);

    Mat frame, red;
    while (true)
    {
        capture >> frame;
        if (frame.empty())
            break;

        Mat display = frame.clone();

        // 预处理
        armor.pretreatment(frame, red);

        // 检测装甲板
        armor.contoursfind(display, red);

        imshow("Binary", red);
        imshow("Armor Detection", display);

        if (waitKey(30) == 27)  // ESC退出
            break;
    }

    destroyAllWindows();
    return 0;
}