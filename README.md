# 弹丸计数  
*基于 OpenCV C++ 的绿色弹丸自动计数程序。*  
*对弹丸数量自动检测并输出圆心和编号。*  
- 语言：C++  
- 依赖：OpenCV 4.x  
- 当前版本：src/main.cpp
- 构建目标：`pellet_counter`    

## **设计思路**
- 1、HSV转换+灰度处理+Laplacian边缘强度判断
- 2、通过主色域掩膜筛选（浅绿/黄绿球）：球 H 为 22~45，纸箱 H≈16，可排除纸箱
- 3、形态学去噪：先做 3×3 开运算去噪，再做 5×5 闭运算补小孔，最后填洞得到实心掩膜
- 4、估计参考半径：通过圆度与面积对每个合格轮廓求最大内切圆半径，取中位数作为参考半径
- 5、找候选圆心：对掩膜做距离变换 dt，圆心处 dt 值最大；再做最大值滤波得到局部邻域最大值 dil，对峰值连通域取质心作为候选圆心，最后用参考半径做 NMS 去掉重复峰
- 6、候选校验：通过 ring/edge/Hsd/Hm 来确认检测目标，排除纹理、印刷字区域和杂色区域；通过增加不同的 ring/edge/Hsd/Hm 条件，进行暗色补充检测
- 7、按 0.8r 做 NMS 合并
- 8、最后按 y、x 排序，输出圆心、编号和总数

## **各模块功能**
- 读取图片
- 主色域和暗色域HSV分割：针对暗色球补检
- 形态学开运算和闭运算：去噪和填洞
- dist 距离变换
- NMS 非极大值抑制
- 圆内填充率检测
- 外环占用检测：弹丸之间粘连检测
- Laplacian 平滑度判断
- 暗色球补检
- 主球/暗色球按`0.8r`去重合并
- 按纵坐标大小排序和编号(横坐标补充排序)
- GUI 弹窗 / `--nogui` 无窗口模式
  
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
DT 局部峰值 → NMS 去除非极大值 → 候选圆心  
↓   
fill+ring+edge+hsv 校验  
↓  
暗色掩膜(补检)：H 12~23, S 45~190, V >= 90  
↓  
暗色球检测 → 与主球按 0.8r 去重合并  
↓  
按 y、x 排序  
↓  
绘制圆、编号  
↓  
保存结果图+弹窗显示
```
## **设计创意点**
1. **多色域分层检测**
   双绿色阈值，拆成主色域、暗色域，分别使用 H 22~45 / H 12~23 ，兼顾浅绿球、暗黄绿球。

2. **DT 局部峰 + NMS 处理粘连球**
   通过距离变换局部峰寻找球心，再用 0.85r 的 NMS 保证一球一峰；
   局部峰窗口约 0.5r，可拆开 test3/test4 中距离较近的球。

3. **多特征联合校验，抑制绿色干扰物**
   同时使用圆盘填充率、外环占用、Laplacian 边缘强度、
   HSV 均值/标准差四个维度校验候选圆，
   过滤绿色胶带、绿色线缆、绿色包装等干扰物。

4. **自动半径估计与参数可解释**
   参考半径 r 由高圆度轮廓的 DT 峰值中位数自动估计，
   不需要针对不同图片手动设置球半径；
   阈值均为可解释的几何/颜色参数，便于调参。  

## **程序特点**
- 参考半径自动估计，对同一张图中球大小变化有一定适应性；
- 对绿色干扰物有较好的过滤能力：使用 fill、ring、edge、HSV 多特征校验；
- 使用 DT 局部峰 + NMS 处理粘连球，避免只数轮廓导致的漏计；
- 主色域与暗色域分层检测，可同时覆盖浅绿球和偏暗黄绿球；

## **环境要求**

- C++17
- OpenCV 4.x
- CMake ≥ 3.16
- WSL 

## **编译**

```bash
cmake -S . -B build
cmake --build build --target pellet_counter -j4
```

## 运行

```bash
./build/pellet_counter


./build/pellet_counter data/images/test1.png data/results/result1.png


./build/pellet_counter data/images/test5.png data/results/result5.png --nogui  

```  

## **效果**

![test1](data/results/result1.png)

![test2](data/results/result2.png)

![test3](data/results/result3.png)

![test4](data/results/result4.png)

![test5](data/results/result5.png)

