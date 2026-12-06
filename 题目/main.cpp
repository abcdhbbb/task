#include "armor.h"
#include "cal.h"
const double w=0.135;
const double h=0.056;
int main()
{
    VideoCapture cap("input/Video.mp4");
    if(!cap.isOpened()){
        cout<<"视频读取失败";
        return -1;
    }
    int frame_id=0,candidate_id=0;
    double time_s=0;
    int detect_valid=0,pnp_valid=0;
    double tx=0,ty=0,tz=0,rx=0,ry=0,rz=0,distance=0;
    double average=0;
    vector<Observation> obs;
    double fps=cap.get(CAP_PROP_FPS);
    int height=cap.get(CAP_PROP_FRAME_HEIGHT);
    int width=cap.get(CAP_PROP_FRAME_WIDTH);
    VideoWriter writer("output/result.avi",VideoWriter::fourcc('M', 'J', 'P', 'G'),fps,Size(width, height));
    if(!writer.isOpened()){
        cout<<"视频创建失败"<<endl;
        return -1;
    }
    Mat img;
    while(cap.read(img)){
        time_s=frame_id/fps;
        detect_valid=0,pnp_valid=0;
        tx=0,ty=0,tz=0,rx=0,ry=0,rz=0,distance=0;
        average=0,candidate_id=0;
        Result result=text(img);
        Mat display=result.imgres;
        if(!result.armors.empty()){
            candidate_id=result.armors.size();
            detect_valid=1;
            for(int z=0;z<result.armors.size();z++){
                Armor armor=result.armors[z];
                vector<Point2d> imgpoints{
                Point2d(armor.corners[0]),Point2d(armor.corners[1]),
                Point2d(armor.corners[2]),Point2d(armor.corners[3])
                };
                vector<Point3d> objectpoints{
                {-w/2,-h/2,0},
                {w/2,-h/2,0},
                {w/2,h/2,0},
                {-w/2,h/2,0}
                };
                Mat K = (Mat_<double>(3, 3) <<
                1781.053454,0.0,510.5751561,
                0.0,1781.686873,472.9735763,
                0.0,0.0,1.0);
                Mat D = (Mat_<double>(1, 5) <<
                -0.04420740074,
                -0.1081537096,
                -0.0006506219039,
                0.0002357380215,
                0.466737247);
                Mat rvec,tvec;
                bool pnpok=solvePnP(objectpoints,imgpoints,K,D,rvec,tvec);
                if(pnpok==true){
                    pnp_valid=1;
                    vector<Point2d> projectpoints;
                    projectPoints(objectpoints,rvec,tvec,K,D,projectpoints);
                    double sum=0;
                    for(int i=0;i<4;i++){
                        double x=projectpoints[i].x-imgpoints[i].x;
                        double y=projectpoints[i].y-imgpoints[i].y;
                        double res=sqrt(x*x+y*y);
                        sum+=res;
                    }
                    average=sum/4;
                    for(int i=0;i<4;i++){
                    circle(display,armor.corners[i],5,Scalar(255,0,0),2);
                    circle(display,projectpoints[i],5,Scalar(0,255,0),-1);
                    line(display,armor.corners[i],projectpoints[i],Scalar(0,0,255),2);
                    }
                    tx=tvec.at<double>(0);
                    ty=tvec.at<double>(1);
                    tz=tvec.at<double>(2);
                    rx=rvec.at<double>(0);
                    ry=rvec.at<double>(1);
                    rz=rvec.at<double>(2);
                    Observation o;
                    o.frame_id = frame_id;
                    o.time_s = time_s;
                    o.rvec=rvec;
                    o.tvec=tvec;
                    o.average=average;
                    o.candidate_id=z;
                    o.corners=armor.corners;
                    o.center=armor.center;
                    obs.push_back(o);
                    distance=sqrt(tx*tx+ty*ty+tz*tz);
                    string text=to_string(distance)+"m";
                    putText(display,text,armor.center,FONT_HERSHEY_SIMPLEX,0.5,Scalar(0,0,255),2);
                }else{
                    pnp_valid=0;
                    string text="PNP is not ok";
                    putText(display,text,armor.center,FONT_HERSHEY_SIMPLEX,0.5,Scalar(0,0,255),2);
                }
            }
        };
        writer.write(display);
        imshow("Img",display);
        waitKey(20);
        if (getWindowProperty("Img", WND_PROP_VISIBLE) < 1) {
            break;
        }
        frame_id++;
    }
    Vec3d axis=cal(obs);
    cout<<"有效观测数量"<<obs.size()<<endl;
    cout<<"转轴的方向:"<<endl;
    cout<<"x:"<<axis[0]<<" "<<"y:"<<axis[1]<<" "<<"z:"<<axis[2]<<endl;
    for(int i=0;i<obs.size();i++){
        double x=obs[i].tvec.at<double>(0);
        double y=obs[i].tvec.at<double>(1);
        double z=obs[i].tvec.at<double>(2);
        double s=x*axis[0]+y*axis[1]+z*axis[2];
        //cout<<s<<endl;
        double s_minus=0.262242,s_middle=0.341458,s_max=0.427003;
        double cut1=(s_minus+s_middle)/2;
        double cut2=(s_middle+s_max)/2;
        if(s<cut1){
            obs[i].id="minus";
        }else if(s<cut2){
            obs[i].id="middle";
        }else{
            obs[i].id="max";
        }
    }
    distancefiter(obs);
    vector<Point2d> points_2d;
    vector<double> zs;
    Vec3d refercence(1.0,0,0);
    Vec3d e0=Position(refercence,axis);
    double e0length=norm(e0);
    if(e0length<1e-6){
        Vec3d refencence(0,0,1.0);
        e0=Position(refencence,axis);
        e0length=norm(e0);
    }
    e0/=e0length;
    Vec3d e90=axis.cross(e0);
    double e90length=norm(e90);
    e90/=e90length;
    for(int i=0;i<obs.size();i++){
        if(obs[i].id=="middle"){
            Vec3d p(obs[i].tvec.at<double>(0),obs[i].tvec.at<double>(1),obs[i].tvec.at<double>(2));
            double x=p.dot(e0);
            double y=p.dot(e90);
            points_2d.push_back(Point2d(x,y));
            zs.push_back(p.dot(axis));
        }
    }
    if(points_2d.size()<3){
        cout<<"数量不足,拟合失败"<<endl;
        return -1;
    }
    int count=points_2d.size();
    Mat A(count, 3, CV_64F);
    Mat b(count, 1, CV_64F);

    for(int i = 0; i < count; i++)
    {
        double x = points_2d[i].x;
        double y = points_2d[i].y;
        A.at<double>(i, 0) = 2.0 * x;
        A.at<double>(i, 1) = 2.0 * y;
        A.at<double>(i, 2) = 1.0;
        b.at<double>(i, 0) = x * x + y * y;
    }
    Mat result;
    bool solved = solve(A,b,result,DECOMP_SVD);
    if(solved==false)
    {
        cout << "旋转中心拟合失败" << endl;
        return false;
    }
    double centerx = result.at<double>(0);
    double centery = result.at<double>(1);
    double z=0.0;
    for(int i=0;i<zs.size();i++){
        z+=zs[i];
    }
    z/=zs.size();
    Vec3d _3dcenter=e0*centerx+e90*centery+z*axis;
    MapResult mapA=Res(obs,_3dcenter,axis,e0,e90,2.0*PI/3.0,-2.0*PI/3.0);
    MapResult mapB=Res(obs,_3dcenter,axis,e0,e90,-2.0*PI/3.0,2.0*PI/3.0);
    if(!mapA.ok||!mapB.ok){
        cout<<"相位拟合失败"<<endl;
        return -1;
    }
    MapResult select;
    double largeerror=0.0;
    double selectminus=0.0;
    double selectmax=0.0;
    if(mapA.error<mapB.error){
        select=mapA;
        selectminus=2.0*PI/3.0;
        selectmax=-2.0*PI/3.0;
    }else{
        select=mapB;
        selectminus=-2.0*PI/3.0;
        selectmax=2.0*PI/3.0;
    }
    largeerror=max(mapA.error,mapB.error);
    bool mapok=select.error<largeerror&&select.error<0.9*largeerror;
    cout << "mapA error: " << mapA.error << endl;
    cout << "mapB error: " << mapB.error << endl;
    cout << "map accepted: " << mapok << endl;
    int Count[3] = {0};
    double firstTime = 1e9;
    double lastTime = -1e9;
    for(int i = 0; i < obs.size(); i++)
    {
        if(obs[i].id == "minus")
        {
            Count[0]++;
        }
        else if(obs[i].id == "middle")
        {
            Count[1]++;
        }
        else if(obs[i].id == "max")
        {
            Count[2]++;
        }
        firstTime = min(firstTime, obs[i].time_s);
        lastTime = max(lastTime, obs[i].time_s);
    }
    bool initialized =(Count[0] >= 10 &&Count[1] >= 10 &&Count[2] >= 10 &&lastTime - firstTime >= 0.5 &&mapok);
    ofstream ofs("output/states.csv",ios::out);
    if(!ofs.is_open()){
        cout<<"文件创建失败"<<endl;
        return -1;
    }
    vector<FrameState> states(frame_id);
    for(int i = 0; i < obs.size(); i++)
    {
        int f = obs[i].frame_id;
        if(states[f].valid==false||obs[i].average<states[f].average)
        {
            states[f].valid = true;
            states[f].id=obs[i].id;
            states[f].average =obs[i].average;
        }
    }
    ofs << "frame_id,time_s,state_status,segment_id,"
            "primary_plate_id,rotation_center_x_m,"
            "rotation_center_y_m,rotation_center_z_m,"
            "axis_x,axis_y,axis_z,theta_rad,omega_rad_s\n";
    for(int f = 0; f < states.size(); f++)
    {
        double t = f / fps;
        if(states[f].valid==false)
        {
            ofs << f << "," << t<< ",no_observation,,,,,,,,,,\n";
            continue;
        }
            if(initialized == false)
        {
            ofs << f << "," << t<< ",initializing,,,,,,,,,,\n";
            continue;
        }
        double theta =select.theta0 +select.omega * (t - select.t0);
        ofs << f << "," << t<< ",valid,0,"
         << states[f].id << ","
         << _3dcenter[0] << ","
         << _3dcenter[1] << ","
         << _3dcenter[2] << ","
         << axis[0] << ","
         << axis[1] << ","
         << axis[2] << ","
         << theta << ","
         << select.omega
         << "\n";
    }
    for(int i = 0; i < obs.size(); i++){
        int f = obs[i].frame_id;
        if(states[f].valid == false)
        {
            continue;
        }
        if(obs[i].id == states[f].id &&obs[i].average == states[f].average)
        {
            obs[i].used_state = 1;
            obs[i].used_distancefiter = 1;
        }
    }
    ofstream obsfile("output/obs.csv",ios::out);
    if(!obsfile.is_open()){
        cout<<"文件创建失败"<<endl;
        return -1;
    }
    for(int i=0;i<obs.size();i++){
        double centerx=(obs[i].corners[0].x+obs[i].corners[1].x+obs[i].corners[2].x+obs[i].corners[3].x)/4;
        double centery=(obs[i].corners[0].y+obs[i].corners[1].y+obs[i].corners[2].y+obs[i].corners[3].y)/4;
        obsfile<< obs[i].frame_id << ","
        << obs[i].time_s << ","
        << obs[i].candidate_id << ","
        << obs[i].corners[0].x << ","
        << obs[i].corners[0].y << ","
        << obs[i].corners[1].x << ","
        << obs[i].corners[1].y << ","
        << obs[i].corners[2].x << ","
        << obs[i].corners[2].y << ","
        << obs[i].corners[3].x << ","
        << obs[i].corners[3].y << ","
        << centerx << ","
        << centery << ","
        << obs[i].id << ","
        << obs[i].PnP_valid << ","
        << obs[i].tvec.at<double>(0) << ","
        << obs[i].tvec.at<double>(1) << ","
        << obs[i].tvec.at<double>(2) << ","
        << obs[i].average << ","
        << obs[i].used_state << ","
        << obs[i].used_distancefiter << ","
        << obs[i].distance << ","
        << obs[i].distancefiter << ","
        << "\n";
    }
    FilterTest();

    cap.release();
    writer.release();

    return 0;
}
