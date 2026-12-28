# IA-Tracker · S71

本分支的 [Gazebo 入口](run-r75.sh) 固定使用 **S71**，对应 R75 的 `paper/sight_mode=S71`。A0 与 S71 共用 P2、G3-tail、B7、M3 和单次 L-BFGS。A0 使用原通视项，S71 启用预测修订方向补偿和三次 B 样条距离场。两版按 R75 实测方式共享源码，仅切换运行模式。

## 运行本分支

需要项目原有的 ROS Noetic、Gazebo Classic 及编译依赖。在仓库根目录执行以下命令，在新目录构建并运行 72002 一场。省略地图编号可运行 72001–72008 各一次。可传入多个地图编号。

```bash
bash run-r75.sh "$(mktemp -d /tmp/ia-S71.XXXXXXXX)" 72002
```

每场开始前加载完整预建地图。结果在输出目录的 `runs/S71/B7/G3-tail/H/future_first/` 下，可在各场的 `tracking.log` 核对 `R73 sight=S71 G3-tail=1 B7=1 M3=1`。R73 是节点日志沿用的前缀。

## 版本与结果

- [R75 实际运行源码](research/full_sim/s71-snapshot/current) 和 [R48 公共参数](research/full_sim/s71-snapshot/inputs/r48.yaml)。目录名 s71-snapshot 沿用实验归档名称，包含两种模式。原 catkin 工程的默认启动参数未变。
- [三组对照复现步骤](research/full_sim/s71-snapshot/README.md) 和 [八张图的结果与适用范围](research/full_sim/r75/RESULTS.md)。单独运行本分支与三组交错运行的主机负载不同。
- [逐场结果](research/full_sim/s71-snapshot/results/detail.csv) 和 [离线消融](research/full_sim/s71-snapshot/offline/R72.md)。大型 Gazebo 原始日志留在实验机。
