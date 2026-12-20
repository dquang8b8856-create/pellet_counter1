# 弹丸计数  
*基于 OpenCV C++ 的绿色弹丸自动计数程序。*  
*对弹丸数量自动检测并输出圆心和编号。*  
- 语言：C++  
- 依赖：OpenCV 4.6.0
- 当前版本：src/main1.cpp
- 构建目标：`pellet_v1`

## 目录结构

```text
pellet_counter1/
├── CMakeLists.txt                  # CMake 构建配置，目标 pellet_v1（src/main1.cpp）
├── src/
│   ├── main1.cpp                   # 最终版本源码
│   └── main.cpp                    # 早期版本源码
├── data/
│   ├── images/                     # 测试图片 test1.png ~ test5.png
│   └── results/                    # 检测结果图 result1.png ~ result5.png
├── README.md                       # 项目说明与设计思路
├── README.docx                     # README 的 Word 版本
├── README.pdf                      # README 的 PDF 版本
├── release/
│   └── pellet_counter1_main1_release_20261220_final.zip  # 可运行交付包
├── 记录.md                         # 开发过程记录
├── build/                          # CMake 构建产物（不提交）
└── .vscode/                        # 本地开发配置（不提交）
```

交付包内还包含 `SETUP.md`、`scripts/`、`Dockerfile`、`demo.mp4` 等文件，详见包内 `SETUP.md`。

## AI 使用与文献参考
### AI 使用（知识点提取）
- 1、distanceTransform距离变换的用法
- 2、Laplacian、abs边缘强度，拉普拉算子的用法
- 3、dilate、connectedComponentsWithStats局部峰值寻找(如何使用)
- 4、circle函数生成掩膜(用法)
- 5、countNonZero的多种用法:计算像素的数量、填充率、外环占用率
- 6、mean、meanStdDev(用法)：如何计算圆盘内Laplacian平均值，计算dc掩膜区域内HSV每个通道的均值和标准差。
- 7、`GaussianBlur` 用法：对 S 通道去噪，如 `GaussianBlur(channels[1], manbo, Size(5, 5), 0);`
- 8、HoughCircles(...)用法，HOUGH_GRADIENT：梯度Hough圆检测
- 9、代码错误检查，*****模仿了README书写排版(不是内容)*****
### 参考文献
- 1、`luisaferreirass/computer_vision`：<https://github.com/luisaferreirass/computer_vision>  
  参考：HSV 分颜色掩膜、掩膜上 Hough、环形区域验证、近圆心合并、重度重叠时的自定义 Hough；对应 `cha_yuan_jian_ce()`、`addDimBalls()`、`yuan_xin_xiu_zheng()`。
- 2、`Hojjat77-kaz/opencv-watershed-segmentation`：<https://github.com/Hojjat77-kaz/opencv-watershed-segmentation>  
  参考：距离变换、连通域、分水岭分离粘连目标；对应 `ban_jing_gu_ji()`、`qiu_jian_ce()` 的 DT 局部峰思路。
- 3、`TomaszAugustyn/colored-objects-recognition-opencv`：<https://github.com/TomaszAugustyn/colored-objects-recognition-opencv>  
  参考：HSV 分颜色阈值、轮廓面积过滤、面积中位数估计；对应 `go_jian_yan_mo()` 及面积辅助思路。
- 4、`luisaferreirass/computer_vision/tarefa6/main.py`：<https://github.com/luisaferreirass/computer_vision/blob/main/tarefa6/main.py>  
  参考：累加器峰值 NMS（`picos_acumulador`）；对应 `qiu_jian_ce()` 的 NMS 思路。

## **设计思路**
- 1、HSV转换+灰度处理+Laplacian边缘强度判断
- 2、通过主色域掩膜筛选（浅绿/黄绿球）：球H为 22~45，纸箱H≈16，可排除纸箱
- 3、形态学去噪：先做3×3开运算去噪，再做5×5闭运算补小孔，最后填洞得到实心掩膜
- 4、估计参考半径：通过圆度与面积对每个合格轮廓求最大内切圆半径，取中位数作为参考半径
- 5、找候选圆心：对掩膜做距离变换dt，圆心处dt值最大；再做最大值滤波得到局部邻域最大值dil，对峰值连通域取质心作为候选圆心，最后用参考半径做 NMS 去掉重复峰
- 6、候选校验：通过ring/edge/Hsd/Hm来确认检测目标，排除纹理、印刷字区域和杂色区域；通过增加不同的ring/edge/Hsd/Hm条件，进行暗色补充检测
- 7、暗色球补检：使用暗色掩膜补充偏暗黄绿球，结果按 0.8r 与主球去重合并。
- 8、暗弱球 Hough 补检：使用不填洞的暗弱掩膜 H 12~23、S 40~200、V≥50，在 S 通道上做 Hough 圆检测，校验后按 0.80r 去重合并。
- 9、Hough 圆心修正：遍历已检测球，在 0.8r 范围内寻找未使用的 Hough 圆心，用它替换原来的 DT 圆心，改善 test3/test4 中粘连球的圆心偏移。
- 10、最后按 y、x 排序，输出圆心、编号和总数

## **各模块功能**
- 读取图片
- 主色域和暗色域HSV分割：针对暗色球补检
- 形态学开运算和闭运算：去噪和填洞
- dist距离变换
- NMS非极大值抑制
- 圆内填充率检测
- 外环占用检测：弹丸之间粘连检测
- Laplacian 平滑度判断
- 暗色球补检
- 主球/暗色球按 0.8r 去重合并
- 暗弱球 Hough 补检
- Hough 圆心修正
- 按纵坐标大小排序和编号（横坐标补充排序）
- GUI 弹窗和nogui 无窗口模式
  
## **检测流程**
  
```text   
输入图片    
↓  
BGR → HSV、Gray → Laplacian    
↓    
主掩膜(初筛)：H 22~45, S 35~190, V >= 90  
↓  
通过高圆度轮廓的 DT 峰值中位数估计参考半径 r  
↓    
DT 局部峰值 → NMS 非极大值抑制 → 候选圆心  
↓   
fill+ring+edge+hsv 校验  
↓  
暗色掩膜(补检)：H 12~23, S 45~190, V >= 90  
↓  
暗色球检测 → 与主球按 0.8r 去重合并  
↓  
暗弱掩膜：H 12~23, S 40~200, V >= 50
↓
Hough 圆检测 → 暗弱球校验 → 按 0.80r 去重合并
↓   
Hough 圆心修正（距离 < 0.8r 时替换 DT 圆心）
↓
按 y、x 排序  
↓  
绘制圆、编号  
↓  
保存结果图+弹窗显示
```
## **设计创意点**
1. **多色域分层检测**
   三组绿色阈值，拆成主色域、暗色域、暗弱色域，分别使用 H 22~45、H 12~23（V≥90）、H 12~23（V≥50），覆盖浅绿球、暗黄绿球和低亮度球。

2. **DT局部峰值+NMS处理粘连球**
   通过距离变换局部峰寻找球心，再用0.85r的NMS保证一球一峰；局部峰窗口约0.5r，可拆开test3/test4中距离较近的球。

3. **多特征联合校验，排除绿色干扰物**
   同时使用圆盘填充率、外环占用、Laplacian边缘强度、HSV均值和标准差四个维度校验候选圆，
   过滤绿色胶带、绿色线缆、绿色包装等干扰物。

4. **自动半径估计与参数可解释**
   参考半径r由高圆度轮廓的DT峰值中位数自动估计，
   不需要针对不同图片手动设置球半径；
   阈值均为可解释的几何/颜色参数，便于调参。  
5. **暗弱球Hough补检**  
    test5 中两颗暗弱球的V约为79和89，低于原暗色掩膜的V ≥ 90下限，普通DT检测会漏掉。增加暗弱掩膜并在S通道上用Hough圆检测后，test5由14颗补到16颗。
6. **Hough 圆心修正**  
   test3 底部三颗粘连球、test4白球旁两颗近邻球的DT圆心容易出现偏移。
   对每个已检测球，在0.8r范围内寻找最近的未使用 Hough 圆心，
   找到后替换原来的DT圆心。圆心修正不改变数量，但能让红圈更贴近球心。   

## **程序特点**
- 参考半径自动估计，对同一张图中球大小变化有一定适应性；
- 对绿色干扰物有较好的过滤能力：使用 fill、ring、edge、HSV 多特征校验；
- 使用 DT 局部峰 + NMS 处理粘连球，避免只数轮廓导致的漏计；
- 主色域、暗色域、暗弱域分层检测，可同时覆盖浅绿球、偏暗黄绿球和低亮度球；
- 在主检测、暗色补检之外，增加 Hough 暗弱球补检，提高低亮度球召回；
- 增加 Hough 圆心修正，对存在对应 Hough 圆的粘连球修正 DT 圆心偏移。

## **环境要求**

- C++17
- OpenCV 4.6.0
- CMake ≥ 3.16
- WSL 

## **编译**

```bash
cmake -S . -B build
cmake --build build --target pellet_v1 -j4
```

## 运行

```bash
./build/pellet_v1


./build/pellet_v1 data/images/test1.png data/results/result1.png


./build/pellet_v1 data/images/test5.png data/results/result5.png --nogui  

```  

## 测试结果

| 图片 | 数量 |
|---|---:|
| test1 | 22 |
| test2 | 10 |
| test3 | 14 |
| test4 | 12 |
| test5 | 16 |

## **效果**

![test1](data/results/result1.png)

![test2](data/results/result2.png)

![test3](data/results/result3.png)

![test4](data/results/result4.png)

![test5](data/results/result5.png)
 
