# PX4 X500 · ROS 2 闭环跟踪实验

[三维回放](index.html) · [逐次结果](results.csv) · [分组汇总](summary.csv)

在 PX4 SITL、Gazebo X500 和 ROS 2 Jazzy 上，用同一套 Minimum Snap 参考轨迹比较 PID、NMPC、INDI 和 GP-NMPC。下载仓库后，用浏览器打开 `index.html` 即可离线回放。

![PX4 X500 三维轨迹与跟踪误差](preview.png)

## 结果速览

32 次完整飞行均按指定门序完成，落地并自动上锁，飞控内部日志核验 32/32 通过。两张图、四个控制器各运行四次，每个配置下两次。前 16 次使用代理时间同步，累计出现 24 次同步重置。后 16 次采用 Gazebo 时钟，未出现同步重置，控制指令最大间隔 40 ms。所有 ULog 的 dropout 计数均为零。

最终仿真时钟配置下，每个控制器共四次。各次先按 Gazebo 真值计算三维误差 P95，再按试次等权平均。单位为厘米。

|控制器|双门|LSY|两图平均|通过|
|---|---:|---:|---:|---:|
|PID|21.26|30.83|26.05|4/4|
|NMPC|20.74|27.33|24.04|4/4|
|INDI|14.66|28.16|21.41|4/4|
|GP-NMPC|17.88|29.10|23.49|4/4|

最终配置中，INDI 的平均 P95 最低，LSY 单独看则是 NMPC 最低。若合并两种时间配置，平均值最低的是 GP-NMPC（21.84 cm），其次为 INDI（22.22 cm）。这种排序变化以及每组较少的试次都表明，目前适合验证工程集成，尚不能据此确定哪种算法普遍更优。

## 已有的 Ubuntu 环境

本次实验在 Ubuntu 笔记本上运行。Docker 镜像 pnc-x500:runtime 包含飞行实验所需的系统依赖。工作区保留 PX4、编译好的 ROS 2 消息、轨迹文件和全部原始日志。下列命令打开已完成的实验。

```bash
cd ~/Crazyflie-PnC-Comparison/x500-sitl
xdg-open index.html
```

重新运行四个控制器、两张地图并生成独立报告。每个地图上的四组并行执行，每次运行创建带时间戳的新目录。需在上述 Ubuntu 目录执行。

```bash
bash reproduce.sh
```

单独运行一组时可用以下命令。将 PID 换成 NMPC、INDI 或 GP-NMPC。将 gates 换成 lsy 可切换地图。

```bash
group="one-$(date +%Y%m%d-%H%M%S)"
bash batch.sh "$group" gates PID
docker run --rm --network none -v "$PWD:/lab" -w /lab --entrypoint python3 pnc-x500:runtime score.py "$group"
docker run --rm --network none -v "$PWD:/lab" -w /lab --entrypoint python3 pnc-x500:runtime audit.py "$group"
```

重新编译 C++ 控制器或生成地图用 `bash compile.sh`。校验并重建本次全量报告用 `bash analyze.sh check course runA simclock runB`，该命令会刷新主目录中的报表。运行器的飞行阶段采用独立、无外部网络的 Docker 容器，只有回环网络。飞行命令仅用于这个仿真环境。

## 从源码构建

新的 Ubuntu 目录可用 `bash install.sh`，然后执行 `bash reproduce.sh`。脚本按本次构建过程整理，默认依赖 Duke 课程的 ROS 2 Jazzy 基础镜像，本机已有该镜像。其他机器需要有镜像访问权限，也可通过 BASE_IMAGE 指定自备的等效环境，至少包括 Jazzy、colcon、Gazebo Harmonic 开发包、Gazebo Transport Python 绑定、Eigen、NumPy 和 SciPy。需 Docker、Git 和下载依赖的网络。未在第二台干净机器上测试过全新安装。

- Ubuntu 主机 22.04 x86_64，容器 24.04，ROS 2 Jazzy，Gazebo Sim 8.9.0。
- [PX4 v1.16.2](https://github.com/PX4/PX4-Autopilot/tree/v1.16.2) 与 [官方 X500 模型](https://github.com/PX4/PX4-gazebo-models/tree/e05f4312d3f28aa621157610584a4870406cb6d3/models/x500)。
- [px4_msgs release/1.16](https://github.com/PX4/px4_msgs/tree/392e831c1f659429ca83902e66820d7094591410) 和 [Micro XRCE-DDS Agent 2.4.3](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/v2.4.3)。

## 控制链

1. [prepare.py](prepare.py) 读取两张图的七次 Minimum Snap 航段系数，沿用预实验的空间 5 倍和时间 1.10 倍。给定航点，无在线路径搜索。[world.py](world.py) 将碰撞体与可视化几何一起写入官方 Gazebo 世界，水平平移到以起飞点为原点的位置。双门从高到低，LSY 顺序为 1 → 2 → 3 → 4 → 2。
2. [inside.sh](inside.sh) 启动独立 PX4、Gazebo、Micro XRCE-DDS Agent 和仅连接回环地址的模拟地面站。每次启动使用独立 rootfs 和新参数文件。无 GUI，不修改旧 Crazyflie 仿真。相机非本实验所需，因此在运行副本中移除不可用的 GstCameraSystem 插件。
3. [fly.py](fly.py) 的 ROS 2 节点通过位置指令完成起飞和悬停。随后切换到 Offboard 姿态模式，通过 [VehicleAttitudeSetpoint](https://docs.px4.io/v1.16/en/flight_modes/offboard) 发布四元数和总推力。共享 PX4 EKF、姿态环、角速度环、控制分配与 Gazebo 电机模型。跟踪结束后交给 PX4 自动降落并上锁。
4. [bridge.cpp](bridge.cpp) 对接同一个 [C++ 控制器接口](model.hpp)，输入取自 PX4 的 VehicleLocalPosition 和 VehicleAttitude。用局部位置中的加速度估计和上一条指令的推力模型做平动 INDI。Gazebo 位姿用于时钟和评分，未将真值位置、速度作为反馈。ENU 与 NED/FRD 的转换、固定朝东航向和 X500 推力归一化在 fly.py 中实现。
5. [score.py](score.py) 按 Gazebo 的 dynamic_pose 真值时间轴对参考轨迹插值，仅统计空中外部控制段。坐标已平移回轨迹坐标系。最低净空取模型原点到障碍表面或地面的采样距离。通过要求包括过门顺序正确、中心净空至少 0.50 m、峰值误差低于 0.75 m、终点低于 0.25 m、控制指令间隔小于 160 ms、跟踪完整、Offboard 已解锁以及最终落地上锁。未按桨叶包络或逐次接触事件评分。
6. [audit.py](audit.py) 另读 PX4 ULog，去掉模式切换前后各 0.5 s，核对位置和速度环关闭、姿态和角速度环启用、Offboard、四电机输出、失效保护状态和最终落地上锁。审计为消息采样核查。报告只在几何评分及 ULog 核查均通过时记为通过。

## 控制算法和结论边界

- PID 为位置 PID 加前馈。INDI 为平动增量动态逆抗扰实现。两种预测控制都使用自写的投影 iLQR，每步 20 ms，预测 30 步，每周期最多两轮更新。PX4 姿态内环仍用简化一阶响应预测。求解耗时包含 Python 到 C++ 的函数调用，不含 ROS 通信和飞控计算。
- GP-NMPC 的气动残差由先前的合成辨识数据拟合，运行前冻结，用后验均值和导数修正 NMPC 模型。没有用本轮飞行数据训练，也没有声称已在 X500 实机标定。未使用 acados。
- 旧版同步组为 check、course 和 runA。check 与 course 分别是首轮的双门、LSY，第一轮在确认着陆时还发出了一次冗余降落请求，后续已加解锁状态检查。runA 为第二轮。早期 smoke 因课程镜像预置的静态 ROS 对端导致节点无法创建，未起飞，不计作飞行。运行器现在清除了这项配置。
- 新版仿真时钟组为 simclock 和 runB。以 Gazebo 时间给外部消息打时间戳，PX4 SITL 也使用仿真时钟，在此配置下无需将消息时间转换为主机时间。用 X500_GZ_TIME=0 可单独复测原同步方式。两种配置单独汇总，默认采用新版。实验只覆盖标称仿真，没有做风、载荷和时延扫描。重复运行不保证独立同分布，尤其是定位误差受 EKF 和进程调度影响。
- Ubuntu 的每条记录在 `runs/<组>/<地图>_<控制器>/`，包含 commands.csv、truth.csv、track.csv、trial.json、飞行和飞控日志，原始 ULog 在 rootfs/log 下。results.csv 的 sha256 对应 ULog 文件。轻量归档保留文本日志和轨迹，省略容器镜像、上游代码、构建目录与大体积 ULog。

LSY 几何和 PX4 世界分别保留 [LSY 许可](inputs/LSY-LICENSE) 与 [PX4 Gazebo 许可](PX4-GAZEBO-LICENSE)。
