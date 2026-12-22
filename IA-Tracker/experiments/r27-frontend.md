# R27 H · 仿真跟踪前端冻结记录

本版本冻结 Ackermann Hybrid A* 到 MPC 初值之间的行为，供后续后端对照使用。2029 仍有接触，整车安全性尚未通过验收。

## 使用入口

在 ROS Noetic 环境下，从 IA-Tracker 目录构建并加载工作空间。

```bash
catkin_make -DCATKIN_ENABLE_TESTING=ON
catkin_make rollout_test
source devel/setup.bash
devel/lib/ia_tracker/rollout_test
roslaunch ia_tracker paper_sim.launch
```

[paper_sim.launch](../src/tracker/launch/paper_sim.launch) 仅启动仿真跟踪侧节点，仿真器另行提供观测。默认使用模式 A、Bézier 预测、6 × 0.2 s 时域、单初值、单次控制空间 L-BFGS。直接运行 main.launch 或旧版回放入口不会自动选择本配置。仿真未验证真人 IntentNet。

## 冻结边界

- [初始化](../src/tracker/src/tracking/astar.cpp)独立维护 A* 参考，根据已发布的控制拍数推进游标。用当前后轴位姿及上次下发的速度、转角重放余段，检查速率、车身与减速段。MPC 优化结果不会回写 A* 参考。
- 末端观测不满足时，从最远预测时刻逐步回退。每次从当前状态重新搜索，共享 500 次扩展。路径允许提前到达，不保证到达后持续可见。
- 匹配成功时以新路径更新参考。只匹配起点时未来控制置零，短路径仅补零。搜索失败时保留安全且未用尽的旧段，否则使用零初值。零初值仍会进入优化。
- [控制回调](../src/tracker/src/tracking.cpp)保留限幅、制动检查与失测导航。单次求解指正常跟踪阶段。历史比较开关默认关闭。R28 试验中，短时刻仅匹配起点时继续沿用旧段，2029 多失跟 12.55 s，未合入。

## 对照数据

R27 H 的完整 Gazebo 记录，每图一次，每次 186.6 s。下表仅供回归对照。可见率要求无遮挡、距离不超过 5 m 且处于 117.5° 视场。偏角仅统计目标可见且前进速度指令大于 0.05 m/s 的帧。回调耗时包含诊断，不含排队、建图及失测导航。

| 地图 | 可见率 | 失跟 s | 前进平均偏角 | 回调 P95 ms | ODE 接触 |
|---|---:|---:|---:|---:|---|
| 2028 | 33.60% | 123.90 | 5.22° | 2.14 | 无 |
| 2029 | 76.23% | 44.35 | 4.12° | 3.47 | 目标 2.45 s，墙 0.90 s |
| 2031 | 86.71% | 24.80 | 5.28° | 2.59 | 无 |

冻结时独立编译 tracking、prediction、mapping 和 [rollout_test](../src/tracker/test/rollout_test.cpp)，19 项测试通过。三图共复核 3667 次跟踪回调，625 次只匹配起点，88 次未匹配且无可用参考。后续优先检查 2029 在 171–173 s 的优化输出与制动执行。2028 在 62.70 s 遮挡后未重获目标。
