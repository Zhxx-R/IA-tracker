# R73 · Gazebo 通视对照

[本轮报告](RESULTS.md)

这里独立构建 R48 版本的 P2、G3-tail、B7、M3。A0、S71、B1 使用同一套预测、建图和跟踪可执行文件，按 ROS 参数 `/planning/paper/sight_mode` 选择。缺省为 A0。工作区正式包和默认 launch 不受影响。运行目录应放在仓库外，保留 R48 用来选择前端的目录结构。

## 运行

在本目录使用具有 ROS Noetic、Gazebo Classic 11、Eigen、OpenCV 及原项目依赖的 Linux 主机。仿真需要本机回环端口。指定一个新的输出目录，已有记录会复用。相同目录下没有完成的场次会报告目录冲突，以便先保留失败记录。

```bash
# 只编译隔离副本
bash run.sh /tmp/ia-r73-new build
# 仅 2029 的 S71，回放一次
bash run.sh /tmp/ia-r73-single S71 2029 --repeats 1
# A0、S71 和 B1，四图各两遍
bash run.sh /tmp/ia-r73-new all
bash report.sh /tmp/ia-r73-new
```

可单独指定 A0、B1、S71，或用 pair 同时运行 A0 与 S71。种子可选 2029、72014、72008、72005。单方法、单场运行时仅查看 runs.csv、windows.csv 等已具备输入的文件。多方法匹配后才生成配对表。完整三组生成 results/comparison.html。固定种子只固定环境和目标，ROS 调度随系统负载变化。每次重复的执行延迟来自 Gazebo 时钟和 ROS 通信。

## 源码与校验

- fixture.zip 保存 R48 跟踪源码快照、P2 预测源码、映射节点和 Gazebo 回放插件、链接参数、四图墙体与目标轨迹。mapping、libreplay.so 直接使用 R48 二进制，在 launch.py 中与 R42 清单校验。插件源码见 inputs/gazebo.cpp。仅面向同一 Linux 软件环境。
- build.py 在输出目录生成节点源码。预测路径保留观测时刻并透传同一条观测中的朝向。update.inc 只对齐连续三帧，0.2 秒前预测的第二至第六拍对应当前第一至第五拍，末拍不外推。丢帧后重新累计历史。field.inc、ray.inc 与 R71 相同。B1 仅将 0.15 m 固定阈值改为 0.30 m。求解入口为 evaluateR30。原诊断文件 ms.csv.terms 来自不同的 evaluateTerms 路径，不用于解释方向项。
- probe.inc 在规划计时结束后对解轨迹采样诊断。sight.csv 列顺序为采集时间、观测航向、连续帧数、最大横向修订、最大方向补偿、激活点补偿和、最小样条距离、前一规划同点距离的最大变化、上次进入地图回调的 ROS 时刻、位姿时间戳、规划开始时 ROS 时刻。地图回调时间并非传感器采集时间。激活只是对最终轨迹的诊断，不能代表 L-BFGS 所有迭代。
- score.py 按原有 20 Hz 真值口径审计，检查参数、单次求解、500 扩展上限、六拍、控制约束、预测对齐、方向修订和实际接触。主计时取 planning.csv 的 total_ms，包含前端、准备和后端，包含重采样和方向性计算。完整订阅回调 ms.csv 另含诊断和存盘开销。两者均不含地图更新和网络等待。时间统计截至首次接触。
- latency.py 对可辨识的首拍变化，按 5 ms ODE 子步重建新命令生效时刻。只匹配相应的新鲜首拍且命令变化幅值超过 0.01 的样本，拟合残差阈值 1e-5。延迟包含目标观测到执行的全过程，不包含真实视觉网络。focus.py 对比预测目标与计划车姿、真值目标与同一计划车姿、真值目标与实测车姿的偏角。未来真值仅用于评分。
- compare.py 的 smooth.csv 按同图同遍的共同可见、接触前 0.2 s 区间比较实际指令。vRMS、dRMS 是速度与前轮角单拍变化的均方根，单位 m/s 和度。vTV、dTV 是每秒总变差。pair 匹配 A0/S71，all 匹配三组。turns 是除 72005 外的三张过弯图全程。pre_event.csv 的场次窗口按首次失跟截断。view.py 基于 R38 查看器生成同步回放。
