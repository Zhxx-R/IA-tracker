# IA-Tracker · S71 / R75 本地冻结版

本快照保存原工作区的受跟踪源码和修改，以及与其分离的 R75 Gazebo 实验实现。原工程启动默认值保持不变。实验入口见 [R75 说明](../r75/README.md)。当前目录的 current 为实际运行的跟踪源码，inputs 包含 P2 预测源码、Gazebo 插件源文件及 R48 配置。r73/fixture.zip 提供用于重建的源码及依赖。

在快照检出目录的根目录执行下列命令，先校验文件，然后在新目录编译隔离副本。需要项目原有 ROS Noetic 和 Gazebo Classic 环境。

```bash
d=research/full_sim
(cd "$d/s71-snapshot" && sha256sum --quiet -c snapshot.sha256)
out=$(mktemp -d /tmp/ia75.XXXXXXXX)
bash "$d/r75/run.sh" "$out" "$d/s71-snapshot/maps" build
diff -qr "$d/s71-snapshot/current" "$out/current"
```

需要仿真时，在同一个终端执行 `bash "$d/r75/batch.sh" "$out" 0 1`，完成后执行 `bash "$d/r75/report.sh" "$out"`。A0、B1、S71 各跑 72001–72008 一遍，均使用 40 m 预建地图。仅复核结果可直接打开 [汇总](results/totals.csv)、[逐场指标](results/detail.csv) 与 [差值](results/deltas.csv)。

offline 保存 R71、R72 的归档和消融报告。原报告部分链接、诊断绝对路径及回放指向实验机目录。完整 Gazebo 记录单独保存，校验值见 archives.sha256。其余历史轮次的大型工作目录及无关采集文件未打包。
