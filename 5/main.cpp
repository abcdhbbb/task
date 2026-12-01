#include <iostream>
#include <opencv2/opencv.hpp>
#include <algorithm>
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
bool cmp(Point2f a,Point2f b)
{
    if(a.y<b.y){
        return true;
    }else{
        return false;
    }
}
class Result
{
public:
    Mat redmask;
    Mat imgL;
    Mat imgres;
};
Result text(Mat img);

int main()
{
    Mat img=imread("input/input.png");
    if(img.empty()){
        cout<<"图片读取失败";
        return -1;
    }
    Mat imgres=text(img).imgres;
    Mat imgredmask=text(img).imgres;
    Mat imgL=text(img).imgL;
    imwrite("output/redmask.png",imgredmask);
    imwrite("output/imgL.png",imgL);
    imwrite("output/imgres.png",imgres);
    imshow("Img",imgres);
    waitKey(0);



    return 0;
}
Result text(Mat img)
{
    vector<Light> L;
    vector<Armor> Armors;
    Mat imghsv;
    cvtColor(img,imghsv,COLOR_BGR2HSV);
    Mat redlow,redhigh;
    Scalar lower1(0,80,80);
    Scalar higher1(10,255,255);
    inRange(imghsv,lower1,higher1,redlow);
    Scalar lower2(170,80,80);
    Scalar higher2(180,255,255);
    inRange(imghsv,lower2,higher2,redhigh);
    Mat redmask;
    bitwise_or(redlow,redhigh,redmask);
    Mat kernel=getStructuringElement(MORPH_RECT,Size(1,3));
    Mat imgclose;
    //morphologyEx(redmask,imgopen,MORPH_OPEN,kernel);
    //imshow("Imgopen",imgopen);
    morphologyEx(redmask,imgclose,MORPH_CLOSE,kernel);
    vector<vector<Point>> contours;
    vector<Vec4i> h;
    findContours(imgclose,contours,h,RETR_EXTERNAL,CHAIN_APPROX_SIMPLE);
    int j=0;
    Mat imgL=img.clone();
    for(int i=0;i<contours.size();i++){
        int area=contourArea(contours[i]);
        Rect box=boundingRect(contours[i]);
        if(area<30){
            continue;
        }
        if(box.width<5){
            continue;
        }
        if(box.height<20){
            continue;
        }
        if(box.height<=box.width){
            continue;
        }
        cout<<"编号"<<i<<"面积"<<area;
        cout<<"宽度"<<box.width<<"高度"<<box.height<<endl;
        RotatedRect rec=minAreaRect(contours[i]);
        Point2f lpoints[4];
        rec.points(lpoints);
        for(int iz=0;iz<4;iz++){
            line(imgL,lpoints[iz],lpoints[(iz+1)%4],Scalar(0,0,255),2);
        }
        Light light;
        light.color=0;
        light.rec=rec;
        light.center=rec.center;
        light.length=max(rec.size.height,rec.size.width);
        light.height=min(rec.size.height,rec.size.width);
        L.push_back(light);

    }
    Mat imgtemp=img.clone();
    for(int i=0;i<L.size();i++){
        for(int j=i+1;j<L.size();j++){
            if(L[i].color!=L[j].color){
                continue;
            }
            double dx=abs(L[i].center.x-L[j].center.x);
            double dy=abs(L[i].center.y-L[j].center.y);
            double averageL=(L[i].length+L[j].length)/2.0;
            double averageH=(L[i].height+L[j].height)/2.0;
            double lengthradio=max(L[i].length,L[j].length)/min(L[i].length,L[j].length);
            double xradio=dx/averageL;
            double yradio=dy/averageH;
            cout<<"长度比:"<<lengthradio<<endl;
            cout<<"间距差:"<<xradio<<endl;
            cout<<"高度差"<<yradio<<endl;
            if(lengthradio<1.2&&xradio<4.0&&xradio>2.0&&yradio<1.0){
                //line(img,L[i].center,L[j].center,Scalar(0,0,255),2);
                Point2f points[4];
                vector<Point2f> all;
                L[i].rec.points(points);
                for(int k=0;k<4;k++){
                    line(imgtemp,points[k],points[(k+1)%4],Scalar(0,0,255),2);
                    all.push_back(points[k]);
                }
                L[j].rec.points(points);
                for(int k=0;k<4;k++){
                    line(imgtemp,points[k],points[(k+1)%4],Scalar(0,0,255),2);
                    all.push_back(points[k]);
                }
                RotatedRect armorRect=minAreaRect(all);
                Point2f armorpoints[4];
                armorRect.points(armorpoints);
                sort(armorpoints,armorpoints+4,cmp);
                Point2f tl,tr,bl,br;
                if(armorpoints[0].x<armorpoints[1].x){
                    tl=armorpoints[0];
                    tr=armorpoints[1];
                }else{
                    tl=armorpoints[1];
                    tr=armorpoints[0];
                }                
                if(armorpoints[2].x<armorpoints[3].x){
                    bl=armorpoints[2];
                    br=armorpoints[3];
                }else{
                    bl=armorpoints[3];
                    br=armorpoints[2];
                }
                Armor Armor;
                Armor.color=0;
                Armor.corners={tl,tr,br,bl};
                Armor.center.x=(L[i].center.x+L[j].center.x)/2.0;
                Armor.center.y=(L[i].center.y+L[j].center.y)/2.0;
                Armor.rect=boundingRect(Armor.corners);
                Armors.push_back(Armor);
            }
        }
    }
    if(Armors.empty()){
        cout<<"未检测到装甲板"<<endl;
    }
    Mat imgres=imgtemp.clone();
    for(int i=0;i<Armors.size();i++){
        rectangle(imgres,Armors[i].rect.tl(),Armors[i].rect.br(),Scalar(0,0,255),2);
        for(int j=0;j<4;j++){
            putText(imgres,to_string(j),Armors[i].corners[j],FONT_HERSHEY_SIMPLEX,0.7,Scalar(0,255,0),2);
        }
    }
    Result result;
    result.redmask=redmask;
    result.imgL=imgL;
    result.imgres=imgres;
    return result;
}
