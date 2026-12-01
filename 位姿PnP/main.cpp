#include "armor.h"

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
    double fps=cap.get(CAP_PROP_FPS);
    int height=cap.get(CAP_PROP_FRAME_HEIGHT);
    int width=cap.get(CAP_PROP_FRAME_WIDTH);
    VideoWriter writer("output/result.avi",VideoWriter::fourcc('M', 'J', 'P', 'G'),fps,Size(width, height));
    if(!writer.isOpened()){
        cout<<"视频创建失败"<<endl;
        return -1;
    }
    ofstream ofs;
    ofs.open("output/res.csv",ios::out);
    if(ofs.is_open()==false){
        cout<<"文件创建失败"<<endl;
        return -1;
    }
    int totalFrames=cap.get(CAP_PROP_FRAME_COUNT);
    int step = (totalFrames - 1) / 4;
    int Frame0 = 0;
    int Frame1 = step;
    int Frame2 = step * 2;
    int Frame3 = step * 3;
    int Frame4 = totalFrames - 1;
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
        ofs<<frame_id<<","<<time_s<<","<<candidate_id<<endl;
        ofs<<detect_valid<<","<<pnp_valid<<","<<endl;
        if(pnp_valid==1){
            ofs<<tx<<","<<ty<<","<<tz<<","<<distance<<endl;
            ofs<<rx<<","<<ry<<","<<rz<<average<<endl;
        }
        else{
            ofs<<endl;
            ofs<<endl;
        }
        writer.write(display);
        imshow("Img",display);
        waitKey(20);
        if (getWindowProperty("Img", WND_PROP_VISIBLE) < 1) {
            break;
        }
        if(frame_id==Frame0||frame_id==Frame1||frame_id==Frame2||frame_id==Frame3||frame_id==Frame4){
            string str="output/"+to_string(frame_id)+".png";
            imwrite(str,display);
        }
        frame_id++;
    }
    cap.release();
    writer.release();

    return 0;
}
