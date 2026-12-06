#include "cal.h"
#include "armor.h"

Vec3d cal(const vector<Observation>& obs)
{
    vector<Vec3d> ns;
    for(int i = 0; i < obs.size(); i++)
    {
        Mat R;
        Rodrigues(obs[i].rvec, R);
        Vec3d n(R.at<double>(0, 2),R.at<double>(1, 2),R.at<double>(2, 2));
        double nlength = sqrt(n[0] * n[0] +n[1] * n[1] +n[2] * n[2]);
        if(nlength<1e-6)
        {
            continue;
        }
        n[0]/=nlength;
        n[1]/=nlength;
        n[2]/=nlength;
        ns.push_back(n);
    }
    if(ns.size() < 3)
    {
        cout << "法向量数量不足，无法求转轴" << endl;
        return Vec3d(0, 0, 0);
    }
    Mat A(ns.size(),3,CV_64F);
    for(int i=0;i<ns.size();i++){
        A.at<double>(i,0)=ns[i][0];
        A.at<double>(i,1)=ns[i][1];
        A.at<double>(i,2)=ns[i][2];
    }
    Mat S,L,R;
    SVDecomp(A,S,L,R,SVD::FULL_UV);
    Vec3d axis(R.at<double>(2, 0),R.at<double>(2, 1),R.at<double>(2, 2));
    double alength=sqrt(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]);
    if(alength<1e-6){
        cout<<"转轴长度无效"<<endl;
        return Vec3d(0,0,0);
    }
    axis/=alength;
    if(fabs(axis[1])>1e-6){
        if(axis[1]>1e-6){
            axis=-axis;
        }
    }else if(fabs(axis[0])>1e-6){
        if(axis[0]>1e-6){
            axis=-axis;
        }
    }else if(fabs(axis[2])>1e-6){
        if(axis[2]>1e-6){
            axis=-axis;
        }
    }
    return axis;
}
Vec3d Position(Vec3d a,Vec3d b)
{
    return a-b*a.dot(b);
}
bool cmp1(TimedAngle a,TimedAngle b)
{
    if(a.time<b.time){
        return true;
    }
    return false;
}
MapResult Res(
    const vector<Observation>& obs,
    const Vec3d& _3dcenter,
    const Vec3d& axis,
    const Vec3d& e0,
    const Vec3d& e90,
    double minusDelta,
    double maxDelta)
{   
    MapResult output;
    vector<TimedAngle> angleList;

    for(int i = 0; i < obs.size(); i++)
    {
        double delta = 0.0;

        if(obs[i].id == "minus")
        {
            delta = minusDelta;
        }
        else if(obs[i].id == "middle")
        {
            delta = 0.0;
        }
        else if(obs[i].id == "max")
        {
            delta = maxDelta;
        }
         Vec3d p(obs[i].tvec.at<double>(0),obs[i].tvec.at<double>(1),obs[i].tvec.at<double>(2)
        );

        Vec3d relative = p - _3dcenter;
        double x = relative.dot(e0);
        double y = relative.dot(e90);
        double theta = atan2(y, x);
        TimedAngle item;
        item.time = obs[i].time_s;
        item.theta =theta - delta;
        angleList.push_back(item);
    }
    if(angleList.size() < 2)
    {
        return output;
    }
    sort(angleList.begin(),angleList.end(),cmp1);
    for(int i = 1; i < angleList.size(); i++)
    {
        double difference =angleList[i].theta -angleList[i - 1].theta;
        if(difference > PI)
        {
            angleList[i].theta -= 2.0 * PI;
        }
        else if(difference < -PI)
        {
            angleList[i].theta += 2.0 * PI;
        }
    }
    double averaget = 0.0;
    double averagetheta = 0.0;
    for(int i = 0; i < angleList.size(); i++)
    {
        averaget += angleList[i].time;
        averagetheta += angleList[i].theta;
    }
    averaget /= angleList.size();
    averagetheta /= angleList.size();
    double numerator = 0.0;
    double denominator = 0.0;

    for(int i = 0; i < angleList.size(); i++)
    {
        double dt = angleList[i].time - averaget;
        double dtheta = angleList[i].theta - averagetheta;
        numerator += dt * dtheta;
        denominator += dt * dt;
    }
    output.omega = numerator / denominator;
    double t0 = angleList[0].time;
    output.t0=t0;
    output.theta0 =averagetheta + output.omega * (t0 - averaget);
    double ErrorSum = 0.0;
    for(int i = 0; i < obs.size(); i++)
    {
        double delta = 0.0;
        double height = 0.0;
        if(obs[i].id == "minus")
        {
            delta = minusDelta;
            height = -0.102;
        }
        else if(obs[i].id == "middle")
        {
            delta = 0.0;
            height = 0.0;
        }
        else if(obs[i].id == "max")
        {
            delta = maxDelta;
            height = 0.102;
        }
        double predictedTheta =output.theta0 +output.omega *(obs[i].time_s - t0);
        double predictedPhi =predictedTheta + delta;
        Vec3d predictedPosition =_3dcenter+axis * height +e0 * (R * cos(predictedPhi)) +e90 * (R * sin(predictedPhi));
        Vec3d actualPosition(obs[i].tvec.at<double>(0),obs[i].tvec.at<double>(1),obs[i].tvec.at<double>(2));
        Vec3d errorVector =actualPosition - predictedPosition;
        double errorlength =norm(errorVector);
        ErrorSum += errorlength*errorlength;
        output.Count++;
    }

    if(output.Count == 0)
    {
        return output;
    }

    output.error =sqrt(ErrorSum / output.Count);
    output.ok = true;
    return output;
}
double Distancefiter::update(double distance)
{
    history.push_back(distance);
    if(history.size()>5){
        history.erase(history.begin());
    }
    vector<double> sorted=history;
    sort(sorted.begin(),sorted.end());
    return sorted[sorted.size()/2];
}
void distancefiter(vector<Observation>& obs)
{
    Distancefiter minus;
    Distancefiter middle;
    Distancefiter max;
    for(int i=0;i<obs.size();i++){
        double distance=norm(obs[i].tvec);
        obs[i].distance=distance;
        if(obs[i].id=="minus"){
            obs[i].distancefiter=minus.update(distance);
        }else if(obs[i].id=="middle"){
            obs[i].distancefiter=middle.update(distance);
        }else if(obs[i].id=="max"){
            obs[i].distancefiter=max.update(distance);
        }

    }
}

bool FilterTest()
{
    const int pointCount = 601;
    vector<double> distance(pointCount);
    vector<double> observed(pointCount);
    vector<double> filtered(pointCount);
    Distancefiter filter;
    for(int n = 0; n < pointCount; n++)
    {
        double t = n / 100.0;
        distance[n] = n < 200 ? 2.50 : 3.00;
        observed[n] =distance[n] +0.02 * sin(6.0 * PI * t) +0.01 * sin(34.0 * PI * t);
        if(n == 150)
        {
            observed[n] += 0.40;
        }
        filtered[n] = filter.update(observed[n]);
    }
    double obserror1 = 0.0;
    double filterror1 = 0.0;
    for(int n = 0; n < 100; n++)
    {
        obserror1 += fabs(observed[n] - distance[n]);
        filterror1 += fabs(filtered[n] - distance[n]);
    }

    obserror1 /= 100.0;
    filterror1 /= 100.0;

    double obserror2 = 0.0;
    double filterror2 = 0.0;
    for(int n = 300; n < 400; n++)
    {
        obserror2 += fabs(observed[n] - distance[n]);
        filterror2 += fabs(filtered[n] - distance[n]);
    }
    obserror2 /= 100.0;
    filterror2 /= 100.0;

    double obserror150 = fabs(observed[150] - distance[150]);
    double filterror150 =fabs(filtered[150] - distance[150]);

    double stepDelay = -1.0;
    for(int n = 200; n <= pointCount - 3; n++)
    {
        bool reached =
            fabs(filtered[n] - 3.00) <= 0.05 &&
            fabs(filtered[n + 1] - 3.00) <= 0.05 &&
            fabs(filtered[n + 2] - 3.00) <= 0.05;
        if(reached)
        {
            stepDelay = (n - 200) / 100.0;
            break;
        }
    }

    ofstream file("output/filter_test.csv");

    if(!file.is_open())
    {
        return false;
    }

    file << "n,time_s,reference_m,observed_m,filtered_m\n";
    file << fixed << setprecision(9);

    for(int n = 0; n < pointCount; n++)
    {
        file
            << n << ","
            << n / 100.0 << ","
            << distance[n] << ","
            << observed[n] << ","
            << filtered[n]
            << "\n";
    }
    return filterror1 < obserror1 &&
        filterror2 < obserror2 &&
        filterror150 < obserror150 &&
        stepDelay >= 0.0 &&
        stepDelay <= 0.25;
}
