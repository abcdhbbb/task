#pragma once
#include <iostream>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <math.h>
#include <fstream>
#include <string>

using namespace std;
using namespace cv;

class Light{
public:
    RotatedRect rec;
    Point2f center;
    double length;
    double height;
    int color;
};
class Armor
{
public:
    int color;
    Point2f center;
    vector<Point2f> corners;
    Rect rect;
};
class Result
{
public:
    Mat redmask;
    Mat imgL;
    Mat imgres;
    vector<Armor> armors;
};
Result text(Mat img);
bool cmp(Point2f a,Point2f b);