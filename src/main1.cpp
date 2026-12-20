#include <opencv2/opencv.hpp> 
#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace cv;
using namespace std;

struct Peak
{
    int x, y; double d;
};
static Mat go_jian_yan_mo(const Mat& hsv,const Scalar & lo,const Scalar & hi, vector<vector<Point>>& contours){
    Mat mask;
    inRange(hsv, lo, hi, mask);
    morphologyEx(mask, mask, MORPH_OPEN,getStructuringElement(MORPH_ELLIPSE,Size(3,3)));
    morphologyEx(mask, mask, MORPH_CLOSE,getStructuringElement(MORPH_ELLIPSE,Size(5,5)));
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    Mat filled = Mat::zeros(mask.size(),CV_8U);
    if (!contours.empty()){
        drawContours(filled, contours, -1, Scalar(255), FILLED);
    }
    return filled;
}
static Mat buildRawMask(const Mat&hsv, const Scalar& lo, const Scalar& hi){
    Mat mask;
    inRange(hsv,lo,hi,mask);
    morphologyEx(mask,mask,MORPH_OPEN,getStructuringElement(MORPH_ELLIPSE,Size(3,3)));
    morphologyEx(mask,mask,MORPH_CLOSE,getStructuringElement(MORPH_ELLIPSE,Size(5,5)));
    return mask;
}
static double ban_jing_gu_ji(const Mat& mask,const vector<vector<Point>>& contours){
    Mat dtR;
    distanceTransform(mask, dtR, DIST_L2, 5);
    vector<double>rs;
    for (size_t i = 0;i<contours.size();++i){
        const double a = contourArea(contours[i]);
        const double p = arcLength(contours[i],true);
        if(a < 60 || p <= 0)continue;
        if(4.0 * CV_PI * a / (p * p) < 0.72) continue;
        Mat m = Mat::zeros(mask.size(), CV_8U);
        drawContours(m, contours, (int)i, Scalar(255), FILLED);
        double mx = 0;
         minMaxLoc(dtR, nullptr, &mx, nullptr, nullptr, m);
         rs.push_back(mx);
    }
    if(rs.empty()) return 0.0;
    sort(rs.begin(),rs.end());
    return rs[rs.size()/2];
}
static vector<Point> qiu_jian_ce(const Mat&mask, const Mat&vx, const Mat& lp, double r,bool darkPass){
    vector<Point>balls;
    Mat dtP;
    distanceTransform(mask, dtP, DIST_L2, 5);
    const int k = max(3,(int)lround(r)|1);
    Mat dil;
    dilate(dtP, dil, getStructuringElement(MORPH_ELLIPSE, Size(k,k)));
    Mat peaks = (dtP>=dil-1e-3) & (dtP >= 0.5 * r) &(dtP<=1.6 * r);
    peaks.convertTo(peaks, CV_8U, 1.0);     
    Mat lab, stats, cent;
    const int n = connectedComponentsWithStats(peaks, lab, stats, cent, 8, CV_32S);
    vector<Peak> cand;
    for (int i = 1;i<n;i++){
        const int x = (int)cent.at<double>(i, 0),y = (int)cent.at<double>(i, 1);
        cand.push_back({x,y, (double)dtP.at<float>(y,x)});
    }
    vector<Peak>kpt;
    while (!cand.empty()){
        size_t bt = 0;
        for(size_t i = 1; i < cand.size();++i)
            if(cand[i].d>cand[bt].d) bt = i;
        const Peak p = cand[bt];
        cand.erase(cand.begin() + (long)bt);
        bool m = true;
        for (const Peak& q:kpt){
            const double dx = p.x-q.x, dy = p.y-q.y;
            if(dx * dx + dy *dy < (0.85 * r)*(0.85 * r)){ m=false;break;}
        }
        if(m) kpt.push_back(p);
    }
    for(const Peak&p : kpt){
        if(p.d < 0.85 * r || p.d > 1.3*r)continue;
        Mat dc = Mat::zeros(mask.size(),CV_8U);
        circle(dc,Point(p.x,p.y), (int)(0.75 * r),Scalar(255),FILLED);
        const int dN = countNonZero(dc);
        if(dN==0)continue;
        const double fl = countNonZero(mask & dc) / (double)dN;
        if(fl< 0.85)continue;
        Mat an = Mat::zeros(mask.size(), CV_8U);
        circle(an, Point(p.x, p.y), (int)(1.45 * r), Scalar(255), FILLED);
        circle(an, Point(p.x, p.y), (int)(1.1*r),Scalar(0), FILLED);
         const int aN = countNonZero(an);
        if (aN == 0) continue;
        const double rg = countNonZero(mask & an) / (double)countNonZero(an);
          //if (rg > 0.92) continue;
        const double eg = mean(lp, dc)[0];
        Scalar mh, sh;
        meanStdDev(vx, mh, sh, dc);
        const double Hm = mh[0], Hsd= sh[0],Vm=mh[2];
        if(darkPass) {
            if(rg <= 0.92 && eg <= 25 && Hsd <= 3.1 &&
                Hm >= 12 && Hm <= 23 && Vm >= 90 && Vm <= 170){balls.push_back(Point(p.x, p.y));};
        }else{
            if(eg<=25&&(rg<=0.45||(rg<=0.92&&Hsd<=3.1&&Hm>=25))){balls.push_back(Point(p.x,p.y));}
        }
        //balls.push_back(Point(p.x, p.y));         
    }
    return balls;
}
static void tian_jia_an_se_qiu_jian_ce(const Mat& vx, const Mat& lp,double r,vector<Point>& balls){
    vector<vector<Point>>addContours;
    Mat addmask = go_jian_yan_mo(vx, Scalar(12,45,90),Scalar(23,190,255),addContours);
    vector<Point> dark = qiu_jian_ce(addmask,vx,lp,r,true);
    for(const Point&b:dark){
        bool ne = false;
        for(const Point& q : balls){
            const double dx = b.x-q.x, dy = b.y-q.y;
            if(dx * dx + dy * dy < (0.8 * r) * (0.8 * r)){
                ne = true;
                break;
            }
        }
        if(!ne)balls.push_back(b);
    }
}
static vector<Vec3f>cha_yuan_jian_ce(const Mat& hsv,double r){
    Mat channels[3];
    split(hsv,channels);
    Mat manbo;
    GaussianBlur(channels[1],manbo,Size(5,5),0);
    vector<Vec3f>circles;
    HoughCircles(manbo,circles,HOUGH_GRADIENT,1.2,max(5,(int)(1.5 * r)),80,20,max(3,(int)(0.7 * r)),(int)(1.3 * r));
    return circles;

}
static void addDimBalls(const Mat& hsv,const Mat& lap, double r, const vector<Vec3f>&circles,vector<Point>&balls){
    Mat maskDim = buildRawMask(hsv,Scalar(12,40,50),Scalar(23,200,255));
    for(const Vec3f& c: circles){
        const int x = cvRound(c[0]);
        const int y = cvRound(c[1]);
        if(x<0||y<0||x>=hsv.cols||y>=hsv.rows)continue;
        Mat disc = Mat::zeros(hsv.size(),CV_8U);
        circle(disc,Point(x,y),(int)(0.75 * r),Scalar(255),FILLED);
        const int gunmu = countNonZero(disc);
        if(gunmu==0)continue;
        if ((countNonZero(maskDim & disc) / (double)gunmu < 0.80) || (mean(lap, disc)[0] > 25)) continue;//暗弱掩膜填充率和圆内平滑度
        Scalar mh,sh;
        meanStdDev(hsv,mh,sh,disc);
        if(sh[0]>3.1||mh[0]<14||mh[0]>23||mh[1]<40||mh[2]>110){continue;} 
        const Point p(x,y);
        bool nr = false;
        for(const Point& q :balls){
            const double dx = p.x-q.x, dy= p.y-q.y;
            if(dx*dx+dy*dy<(0.85*r)*(0.85*r)){nr=true;break;}  
        }if(!nr)balls.push_back(p);
    }
}
static bool pai_xu(const Point&a,const Point&b){if(a.y != b.y)return a.y<b.y;return a.x<b.x;}
 int main (int argc, char** argv){
    cout << "opencv" << CV_VERSION <<  endl;
    const string path = (argc > 1) ? argv[1]:"data/images/test5.png";
    const string outPath = (argc > 2) ? argv[2] : "data/results/result5.png";
    bool showGui = true;
    if (argc > 3 && string(argv[3]) == "--nogui") showGui = false;
    Mat img = imread(path);
    if(img.empty()){
        cerr << "读不到图片"<< path<< endl;
        return -1;
    } 
    cout << img.cols << "x" << img.rows << "img.channels()" << endl;

    Mat hsv, gray, lap;
    cvtColor(img, hsv, COLOR_BGR2HSV);
    cvtColor(img, gray, COLOR_BGR2GRAY);
    Laplacian(gray, lap, CV_32F, 3);
    lap = abs(lap);
    vector<vector<Point>> contours;
    Mat mask = go_jian_yan_mo(hsv,Scalar(22,35,90),Scalar(45,190,255),contours);
    const double r = ban_jing_gu_ji(mask, contours);
    if (r<=0){cout<<"炸单" <<endl;return 0;}
    vector <Point> balls=qiu_jian_ce(mask,hsv,lap,r,false);
    tian_jia_an_se_qiu_jian_ce(hsv,lap,r,balls);
    const vector<Vec3f>hough = cha_yuan_jian_ce(hsv,r);
    addDimBalls(hsv,lap,r,hough,balls);
    sort(balls.begin(),balls.end(),pai_xu);
    Mat out=img.clone();
    putText(out, "count = " + to_string(balls.size()), Point(10, 30),
            FONT_HERSHEY_SIMPLEX, 0.9, Scalar(0, 0, 0), 2);
    for(size_t i = 0;i<balls.size();i++){circle(out, balls[i], cvRound(r),Scalar(0,0,255),2);putText(out,to_string(i + 1),Point(balls[i].x-5,balls[i].y+5),FONT_HERSHEY_SIMPLEX,0.45,Scalar(255,0,0),1);}
    imwrite(outPath, out);
    cout << "单颗半径 r = " << r << ", 候选数 = " << balls.size() << endl;
    cout << "结果已保存: " << outPath << endl;

    if (showGui) {
        imshow("mask", mask);
        imshow("result", out);
        waitKey(0);
    }
    return 0;
 }
