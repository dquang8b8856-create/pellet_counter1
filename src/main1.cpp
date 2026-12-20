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
    int x, y; double d;//(x,y) 圆心坐标;d该点的距离变换值，近似为球半径
};
//go_jian_yan_mo:HSV inRange → 开运算去噪 → 闭运算补缺口 → 提取外轮廓 → 填洞
static Mat go_jian_yan_mo(const Mat& hsv,const Scalar & lo,const Scalar & hi, vector<vector<Point>>& contours){
    Mat mask;
    inRange(hsv, lo, hi, mask);
    morphologyEx(mask, mask, MORPH_OPEN,getStructuringElement(MORPH_ELLIPSE,Size(3,3)));//开运算
    morphologyEx(mask, mask, MORPH_CLOSE,getStructuringElement(MORPH_ELLIPSE,Size(5,5)));//闭运算
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    Mat filled = Mat::zeros(mask.size(),CV_8U);//外轮廓重新填充内部，补掉球面的小孔
    if (!contours.empty()){
        drawContours(filled, contours, -1, Scalar(255), FILLED);
    }
    return filled;
}
//生成不填洞的原始掩膜，用于暗弱球校验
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
        if(a < 60 || p <= 0)continue;//过滤太小的噪点
        if(4.0 * CV_PI * a / (p * p) < 0.72) continue;// 圆度 = 4πA / P²，通过圆度可过滤细长或不规则区域
        Mat m = Mat::zeros(mask.size(), CV_8U);
        drawContours(m, contours, (int)i, Scalar(255), FILLED);
        double mx = 0;
         minMaxLoc(dtR, nullptr, &mx, nullptr, nullptr, m);
         rs.push_back(mx);// 取轮廓内部 DT 最大值，近似为单球半径
    }
    if(rs.empty()) return 0.0;
    sort(rs.begin(),rs.end());
    return rs[rs.size()/2];//用中位数作为参考半径
}
static vector<Point> qiu_jian_ce(const Mat&mask, const Mat&hsv, const Mat& lp, double r,bool darkPass){
    vector<Point>balls;
    Mat dtP;
    distanceTransform(mask, dtP, DIST_L2, 5);//DT距离变换：球心处DT值最大:离背景最远处
    const int k = max(3,(int)lround(r)|1);//局部极大值：窗口大小约等于球半径
    Mat dil;
    dilate(dtP, dil, getStructuringElement(MORPH_ELLIPSE, Size(k,k)));
    Mat peaks = (dtP>=dil-1e-3) & (dtP >= 0.5 * r) &(dtP<=1.6 * r);//取0.5r ~ 1.6r的峰，用于过滤细线、小噪点和大色块
    peaks.convertTo(peaks, CV_8U, 1.0); //转为8位单通道图
    Mat lab, stats, cent;
    const int n = connectedComponentsWithStats(peaks, lab, stats, cent, 8, CV_32S);
    vector<Peak> cand;
    for (int i = 1;i<n;i++){
        const int x = (int)cent.at<double>(i, 0),y = (int)cent.at<double>(i, 1);
        cand.push_back({x,y, (double)dtP.at<float>(y,x)});//选连通域质心作为候选圆心
    }
    //NMS：每次取最大峰值，间距小于 0.85r 的峰只保留一个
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
    // 对候选点逐个校验
    for(const Peak&p : kpt){
        if(p.d < 0.85 * r || p.d > 1.3*r)continue;
        //0.75r圆盘看内部填充率
        Mat dc = Mat::zeros(mask.size(),CV_8U);
        circle(dc,Point(p.x,p.y), (int)(0.75 * r),Scalar(255),FILLED);
        const int dN = countNonZero(dc);//计算像素面积
        if(dN==0)continue;
        const double fl = countNonZero(mask & dc) / (double)dN;//圆盘内同时属于掩膜前景的像素数
        if(fl< 0.85)continue;//要求圆盘填充率 >= 0.85
        //外环1.1r ~ 1.45r的绿色占比，用于区分孤立球/球团:判断是否粘连
        Mat an = Mat::zeros(mask.size(), CV_8U);
        circle(an, Point(p.x, p.y), (int)(1.45 * r), Scalar(255), FILLED);
        circle(an, Point(p.x, p.y), (int)(1.1*r),Scalar(0), FILLED);
         const int aN = countNonZero(an);
        if (aN == 0) continue;
        const double rg = countNonZero(mask & an) / (double)countNonZero(an);
        const double eg = mean(lp, dc)[0];// 圆内平均 Laplacian 响应，要求 <= 25
        //圆内HSV统计
        Scalar mh, sh;
        meanStdDev(hsv, mh, sh, dc);
        const double Hm = mh[0], Hsd= sh[0],Vm=mh[2];
        //按darkPass选择暗色球、普通绿球校验
        if(darkPass) {
            if(rg <= 0.92 && eg <= 25 && Hsd <= 3.1 &&
                Hm >= 12 && Hm <= 23 && Vm >= 90 && Vm <= 170){balls.push_back(Point(p.x, p.y));};//暗色球检验
        }else{
            if(eg<=25&&(rg<=0.45||(rg<=0.92&&Hsd<=3.1&&Hm>=25))){balls.push_back(Point(p.x,p.y));}//粘连球和孤立球检验
        }         
    }
    return balls;
}
//暗色球补检：
//使用 H 12~23, S 45~190, V >= 90 的暗色掩膜检测偏暗黄绿球，
// 再按 0.8r 与主球去重合并。
static void tian_jia_an_se_qiu_jian_ce(const Mat& vx, const Mat& lp,double r,vector<Point>& balls){
    vector<vector<Point>>addContours;
    Mat addmask = go_jian_yan_mo(vx, Scalar(12,45,90),Scalar(23,190,255),addContours);
    vector<Point> dark = qiu_jian_ce(addmask,vx,lp,r,true); // 暗色球使用 darkPass=true 的校验条件
    for(const Point&b:dark){
        bool ne = false;// 与已有主球去重，距离小于 0.8r 视为同一颗球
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
// 在S通道上进行Hough圆检测
// 使用 S 通道是因为绿色球的饱和度与白球/背景差异更明显
// 高斯模糊用于抑制噪声
// 返回 vector<Vec3f>，每个元素为 (x, y, radius)。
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
    Mat maskDim = buildRawMask(hsv,Scalar(12,40,50),Scalar(23,200,255));  // 暗弱球掩膜，不填洞
    for(const Vec3f& c: circles){
        const int x = cvRound(c[0]);
        const int y = cvRound(c[1]);
        if(x<0||y<0||x>=hsv.cols||y>=hsv.rows)continue; // 圆心越界检查
        Mat disc = Mat::zeros(hsv.size(),CV_8U);
        circle(disc,Point(x,y),(int)(0.75 * r),Scalar(255),FILLED);
        const int gunmu = countNonZero(disc);
        if(gunmu==0)continue;
        if ((countNonZero(maskDim & disc) / (double)gunmu < 0.80) || (mean(lap, disc)[0] > 25)) continue;//暗弱掩膜填充率和圆内平滑度： 圆心0.75r圆盘再查填充率
         // 暗弱掩膜填充率 >= 0.80，且圆内平均边缘强度 <= 25
        Scalar mh,sh;
        meanStdDev(hsv,mh,sh,disc);
        if(sh[0]>3.1||mh[0]<14||mh[0]>23||mh[1]<40||mh[2]>110){continue;}  // HSV统计：Hm 14~23，Sm >= 40，Vm <= 110，Hsd <= 3.1
        const Point p(x,y);
        bool nr = false;
        // 与已有球按 0.80r 去重
        for(const Point& q :balls){
            const double dx = p.x-q.x, dy= p.y-q.y;
            if(dx*dx+dy*dy<(0.80*r)*(0.80*r)){nr=true;break;}  
        }if(!nr)balls.push_back(p);
    }
}
//用 Hough 圆心修正 DT 圆心偏移，used能保证每个Hough圆心只匹配一颗球
static void yuan_xin_xiu_zheng(const vector<Vec3f>& circles,double r,vector<Point>& balls) {
    vector<bool> used(circles.size(), false);
    for (Point& p : balls) {
        int best = -1;
        double bestDist = 1e9;
        for (int i = 0; i < (int)circles.size(); ++i) {
            if (used[i]) continue;
            const double dx = circles[i][0] - p.x;
            const double dy = circles[i][1] - p.y;
            const double d = sqrt(dx * dx + dy * dy);
            if (d < 0.8 * r && d < bestDist) {bestDist = d;best = i;}} // 只接受距离小于0.8r的候选
        if (best >= 0) {used[best] = true;p = Point(cvRound(circles[best][0]),cvRound(circles[best][1]));
        }
    }
}
// 按从上到下、从左到右排序：先比较y，y相同再比较x。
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
    //HSV+灰度+Laplacian预处理
    Mat hsv, gray, lap;
    cvtColor(img, hsv, COLOR_BGR2HSV);
    cvtColor(img, gray, COLOR_BGR2GRAY);
    Laplacian(gray, lap, CV_32F, 3);
    lap = abs(lap);
    //主掩膜+估计参考半径r
    vector<vector<Point>> contours;
    Mat mask = go_jian_yan_mo(hsv,Scalar(22,35,90),Scalar(45,190,255),contours);
    const double r = ban_jing_gu_ji(mask, contours);
    if (r<=0){cout<<"炸单" <<endl;return 0;}
    //主球检测
    vector <Point> balls=qiu_jian_ce(mask,hsv,lap,r,false);
    //暗色球补检
    tian_jia_an_se_qiu_jian_ce(hsv,lap,r,balls);
    //Hough 圆检测
    const vector<Vec3f>hough = cha_yuan_jian_ce(hsv,r);
    //暗弱球补检
    addDimBalls(hsv,lap,r,hough,balls);
    //Hough 圆心修正
    yuan_xin_xiu_zheng(hough, r, balls);
    //排序
    sort(balls.begin(),balls.end(),pai_xu);
    //绘制圆、编号、count
    Mat out=img.clone();
    putText(out, "count = " + to_string(balls.size()), Point(10, 30),
            FONT_HERSHEY_SIMPLEX, 0.9, Scalar(0, 0, 0), 2);
    for(size_t i = 0;i<balls.size();i++){circle(out, balls[i], cvRound(r),Scalar(0,0,255),2);putText(out,to_string(i + 1),Point(balls[i].x-5,balls[i].y+5),FONT_HERSHEY_SIMPLEX,0.45,Scalar(255,0,0),1);}
    // 保存结果
    imwrite(outPath, out);
    cout << "单颗半径 r = " << r << ", 最终检测数 = " << balls.size() << endl;
    cout << "结果已保存: " << outPath << endl;
    //弹窗显示
    if (showGui) {
        imshow("mask", mask);
        imshow("result", out);
        waitKey(0);
    }
    return 0;
 }
