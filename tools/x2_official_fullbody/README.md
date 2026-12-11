# 官方 X2 RL Deployment 整机保持适配

直接适配仓库 `aimdk-extra/x2_rl_deploy/x2_rl_deploy_controller`，不改官方原件或机载 SDK。来源及原文件/模型 SHA256 见 `provenance.json`。旧 `tools/x2_pd_deploy` 保留为实验记录，不再作为整机部署入口。

## 已实现

- 沿用官方 PassiveDefault、DampingDefault、JointDefault、四组 publishCommands 以及消息字段映射；省略 ONNX、舞蹈和 RL 状态。
- v1.4 X2-Ultra URDF 生成31关节名称及限位表，按实机手臂 wrist yaw/pitch/roll、头 yaw/pitch 顺序分组。限位表是模型元数据，当前影子阶段没有把它作为实机反馈口径已校准的依据。
- 保持模式从四组 MC 消息取得原目标与逐关节 Kp/Kd。JointDefault 起点/终点均为所捕获的 MC 目标，避免沿用示例的全身默认姿态或增益。保留官方插值框架但此阶段不增加轨迹；它不是站立平衡策略。
- 四组消息全部齐备后才发布；检查身份/数量、有限值、组/关节错误、新鲜度与序号。任一组断流或序号停滞100ms即锁定阻尼。重复序号不刷新序号看门狗。初始缺组时不发布。
- 沿用官方按键语义：X零力矩、圆圈阻尼、三角保持；方块 RL 禁用。检查短手柄报文和1秒手柄接收超时。阻尼为官方示例 Kp0/Kd5，其真实硬件适用性尚未验证。
- 用一个 ROS executor 的2ms timer计算并发布，避免原示例动作标志与多线程共享数据竞争。未声称硬实时。

## 输出边界

真实 `/aima/hal/joint/{arm,leg,head,waist}` 仅作可选输入。输出固定 `/x2_official_lab/joint/{group}/command`，拒绝映射到 HAL。没有 execute 或停止 MC 的入口。`shadow_hold_on_ready` 只用于私有输出，不要求手柄；普通模式要求先收到手柄消息。

当前没有完成实机控制权交接/恢复、全进程死亡保护、驱动限值适配和动力学验证。影子保持只是冻结捕获的目标，不复制原 MC 站立平衡能力。不能停止 MC 后靠这些私有输出维持机器人。

## 构建和验证

可复用 `/tmp/x2_pd_lab_build_20261210` 六种消息测试 workspace；把本目录链接到其 `src/x2_official_fullbody`，加载 Humble 后：

```bash
colcon build --packages-select x2_official_fullbody --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 -B /本仓库/tools/x2_official_fullbody/tests/test_fullbody.py \
  --binary install/x2_official_fullbody/lib/x2_official_fullbody/fullbody \
  --output /新的本机测试结果目录
```

测试固定 localhost、ROS域223，实际启动 C++ 进程，覆盖31关节全组就绪、目标/增益保持、官方手柄状态、RL禁用、四组分别断流、重复序号、非法反馈、手柄断流/短报文与实机话题映射拒绝。报告 `results/official_fullbody_20261210_01/report.json`。断流判定100ms；测试等待轮询观测上界约122ms，不应当作精确控制延迟。

机器人独立工作区 `/home/agi/x2_official_fullbody_ws_20261210` 已编译 ARM 版本。SDK消息环境仍报告原有 ament local_setup 警告，但构建成功。真实数据10秒影子测试报告已取回本机 `results/official_fullbody_20261210_01/shadow_01/`：四组均生成私有命令，观测最大接收间隔20.58/21.67/21.44/24.83ms；整个检查期间四组 HAL 唯一发布者是 mc_ros2_node3397。此结果不证明持续实时性或实机控制安全。

机器人复现实机影子测试（仅私有输出，不切模式）：

```bash
source /opt/ros/humble/setup.bash
source /home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64/share/aimdk_msgs/local_setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/x2_sysid_udp_only_20261209.xml
BASE=/home/agi/x2_official_fullbody_ws_20261210
python3 -B "$BASE/src/x2_official_fullbody/run_shadow.py" \
 --binary "$BASE/install/x2_official_fullbody/lib/x2_official_fullbody/fullbody" \
 --output "$BASE/results/shadow_$(date +%Y%m%d_%H%M%S)"
```

不需要用户重复运行已经通过的影子验证。

## 当前实机阻塞

机上 `/joy` 话题不存在，容器 `ros2 pkg prefix joy` 返回 Package not found；宿主机及容器这次未列出 `/dev/input/js*`。官方示例要求另一条 `joy_node -> /joy` 通路，当前机载手柄可用不等于此通路可用。用户确认仅有手柄，其他独立断动力措施未确认。

下一项现场工作是连接并验证官方独立手柄通路，同时明确进程失效时的现场断动力方式；不是重复关节采集。未安装任何系统包，未改变容器启动参数，未停止/重启 MC。任何真实 HAL 启用仍需后续实现和验证，不能删除当前输出限制就运行。
