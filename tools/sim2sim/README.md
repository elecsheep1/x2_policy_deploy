# v1.4 ONNX 离线 sim2sim

该入口不启动ROS，不建立真实机器人publisher。MuJoCo与ONNXRuntime在Python中运行，观测历史/模式切换/成功锁存/动作限速使用可复用C++核心，通过本地动态库调用。

## 已接入的控制链

MuJoCo root/joint/contact → C++三模式状态机与成功统计 → C++471维观测 → ONNX确定性动作 → C++动作缩放/硬限位/目标限速 → 每2ms限力矩PD → MuJoCo。

- 策略50Hz、物理500Hz，零辅助力，额外人为通信延迟为0。
- 原始action进入last_action；不是processed position target。
- 头部两个非策略关节使用导出训练配置中的默认目标和PD。
- 所有关节按名称映射；MuJoCo hard limits必须与导出URDF一致，否则拒绝。
- 只保留脚底对地面的接触力，最近3物理步最大值供门控，与训练接触历史口径对应。
- 速度口径分开：模式使用根link原点速度，成功判定使用根刚体COM速度（对应训练root_lin_vel_w别名）；角速度使用同一刚体角速度。
- 成功判定保持3秒（按protocol），在模式更新之后执行；成功前禁止BalanceRecovery。
- 跌倒保留成功锁存，新建/reset任务才清零。
- 使用v1.4代理MJCF，并加载其assembly_filters.json中的全部body配对。
- 地面棋盘格、固定镜头，不做相机跟随。

## 文件

- include/controller.hpp：可复用C++核心。复用policy_contract/include/observation.hpp。
- bridge.cpp / bridge.py：C ABI和Python调用；依据源码哈希在结果build目录编译动态库。
- run_mujoco.py：离线回放。
- check_trace.py：使用实际闭环观测对照原PyTorch与ONNX动作。
- tests/test_core.py：对照训练中的真实GoalModeState、GetUpSuccess，以及Torch动作限速公式。

## 一次准备

使用包含MuJoCo和ONNXRuntime的环境。本机是：
`/home/panda/miniconda3/envs/mujoco/bin/python`。
C++核心需要g++，不需要ROS/Eigen/ONNX C++头文件。

需使用含 effort_limit/passive_joints 的新protocol，旧v2导出目录不含这些字段。当前样例位于：
`x2_policy_deploy/artifacts/model200_contract_v3`。
后续成熟checkpoint用policy_contract/export_policy.py导出到新目录，不能仅替换ONNX而保留旧protocol。

## 无画面检查

下面命令从外层 `/home/panda/robotics_ws/x2_style_mimic` 运行：

```bash
/home/panda/miniconda3/envs/mujoco/bin/python \
  x2_policy_deploy/tools/sim2sim/run_mujoco.py \
  --artifact x2_policy_deploy/artifacts/model200_contract_v3 \
  --model x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/robots/x2_ultra_v140/mujoco/x2_v140_proxy.xml \
  --filters x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/robots/x2_ultra_v140/assembly_filters.json \
  --motion x2_style_mimic/data/motions/x2_v140_proxy/clips/90ea21b53b_x2_getup_139_16_umr_v1_50hz.npz \
  --output x2_policy_deploy/results/prone_manual_001 \
  --duration 20
```

不传motion则从默认关节角、目标根高度初始化，不保证该姿态恰好足底着地或动力学平衡。motion只写姿态，速度为0，根高度加0.01m；非0 frame也不会恢复参考速度，不等同于完整RSI。每次新output，不覆盖旧结果。

## 有画面回放

在上述命令末尾增加 `--viewer`。支持GUI的本机终端运行。固定镜头为初始位置，不跟随机器人。

可选单次外部速度扰动：
```text
--push-time 12 --push-dvx 0.15
```
这在仿真世界X方向瞬时增加根线速度，不是力的幅值，也不是实机发送器。

## 输出

- scene.xml：本次实际使用的模型（meshdir为本机绝对路径），含地面与过滤。
- trace.npz：每个策略步的obs/actions/最终位置目标/q/dq/模式/成功标签/接触力/高度/速度/力矩峰值。
- report.json：完成情况、连续站稳、模式转换、各输入文件SHA及限制说明。
- build/：按源码哈希编译的本机动态库，不可直接移植到ARM机器人。

## 真正闭环观测的数值对照

在torch训练环境运行：
```bash
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python \
  x2_policy_deploy/tools/sim2sim/check_trace.py \
  --checkpoint x2_style_mimic/logs/rsl_rl/x2_prone_multimotion/2026-12-07_20-08-39_v140_proxy_successgate_return25_task5_15_10_style40_32_32_scratch20k/model_200.pt \
  --artifact x2_policy_deploy/artifacts/model200_contract_v3 \
  --trace x2_policy_deploy/results/model200_prone_smoke/trace.npz
```
输出trace_parity.json与torch_parity_vectors.npz。比较的是同一批MuJoCo实际观测的动作，不声称PhysX与MuJoCo物理轨迹完全相同。

## 与最终实机部署的边界

目前是离线sim2sim入口，尚未替换原ROS舞蹈控制器中的观测/状态机/推理分支。原控制器不应直接加载本ONNX后发实机命令。
实际设备还需：消息同步、IMU外参、根高度/线速度/接触估计、控制接管和故障交接。

PD在MuJoCo中显式计算并限力矩；PhysX训练使用隐式PD，数值响应不完全相同。没有重放训练随机化、辅助课程或早停。接触模型、积分器也不同。
model_200只是早期链路样例，本次回放未站稳，不能把“无报错”解释成起身/自稳通过，更不能部署实机。

## 测试

```bash
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python \
  x2_policy_deploy/tools/sim2sim/tests/test_core.py
```
当前测试读取本地v3样例协议、生产状态机和成功判定源码；用于本项目工作区回归。
