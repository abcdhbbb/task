#pragma once
#include "armor.h"

const double PI = 3.14159265358979323846;
const double R = 0.275;

class FrameState
{
public:
    bool valid = false;          
    string id;   
    double average=0.0;          
};

class Observation
{
public:
    int frame_id;
    double time_s;
    Mat tvec;             
    Mat rvec; 
    string id;  
    double average;   
    double distance;
    double distancefiter;  
    int candidate_id;
    vector<Point2f> corners;
    Point2f center;
    bool PnP_valid=true;
    int used_state;
    int used_distancefiter;           
};
class MapResult
{
public:
    bool ok=false;
    double theta0 = 0.0;
    double omega = 0.0;
    double error = 0.0;
    int Count = 0;
    double t0=0.0;
};
class TimedAngle
{   
public:
    double time;
    double theta;
};
class Distancefiter
{
public:
    double update(double distance);
private:
    vector<double> history;
    const int size=5;
};

Vec3d cal(const vector<Observation>& obs);
Vec3d Position(Vec3d a,Vec3d b);
bool cmp1(TimedAngle a,TimedAngle b);
MapResult Res(
    const vector<Observation>& obs,
    const Vec3d& _3dcenter,
    const Vec3d& axis,
    const Vec3d& e0,
    const Vec3d& e90,
    double minusDelta,
    double maxDelta);
void distancefiter(vector<Observation>& obs);
bool FilterTest();
