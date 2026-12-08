# X2 起身训练与实机部署交接

更新日期：2026年12月8日。接手对象：另一台电脑上的 AI 与开发者。

当前在进行 X2 Ultra v1.4 接触代理模型的三模式 Goal AMP 训练，同时准备系统辨识、ONNX 导出和 MuJoCo sim2sim。部署工具已完成旧中间模型的数值与短时闭环检查，尚未通过成熟策略的跨引擎能力验收，更没有完成实机策略部署。

## 1 接手时先处理的版本差异

**最重要：12月8日训练又发生了两项改变，不能把12月7日的部署验证当成当前版本验证。**

1. `reset_goal_mode()` 已恢复按出生几何初始化：高度和根/胸倾角达到进入条件的 RSI 出生，直接从 Standing 开始；其他出生从 Recovery 开始。reset 时不使用旧接触力，也不要求“全部先从 Recovery 开始”。
2. actor/critic 已改为 `GoalMLPModel`：只归一化物理观测，六维 goal 原样传入。旧模型是普通 `MLPModel`，全输入统一归一化。

当前部署工具的兼容缺口：

- `tools/policy_contract/export_policy.py` 仍只接受普通 `MLPModel`，且读取 `obs_normalizer._mean/_std/eps`。**它尚不支持当前 GoalMLPModel，不能删除断言硬导出。**
- `tools/sim2sim/include/controller.hpp` 的 reset 仍统一从 Recovery 开始。**它尚未同步新的 RSI 几何初始化规则。**
- 这两点是下一位 AI 应优先修复和回归验证的项目。此交接仅记录发现，没有顺手修改训练或部署实现。

## 2 工作区与 Git 状态

原电脑外层目录：

```text
/home/panda/robotics_ws/x2_style_mimic/
├── x2_style_mimic/       # 训练仓库
└── x2_policy_deploy/     # 部署仓库，独立 Git
```

以下路径通常按外层目录相对表示。换机后不能假定仍有同样用户名和 conda 路径。

截至交接读取：

- 训练仓库最后提交：`17b2936`，Add weighted recovery and standing references, strict AMP pools and refall handling。
- 部署仓库最后提交：`ae27246`，Initial X2 policy deployment project。
- **两个仓库都有大量未提交内容。**v1.4 资产、参考/状态库、新算法文件、tools、artifacts、results 等包含未跟踪文件。
- 仅 clone 远程仓库不能恢复本次工作。交接时要复制实际工作区，或由用户明确授权后完整提交。不要自行 reset/clean/丢弃修改。
- 本次交接没有提交或推送远程，没有保存密码或访问令牌。

常用环境：

| 用途 | 原电脑解释器或环境 |
|---|---|
| IsaacLab 与 Torch | `/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python` |
| MuJoCo 与 ONNXRuntime | `/home/panda/miniconda3/envs/mujoco/bin/python`，Python 3.11 |
| UMR 重定向 | `/home/panda/miniconda3/envs/umr/bin/python` |
| 本机 ROS 编译验证 | `/opt/ros/jazzy/setup.bash` |
| 机器人二开容器 | 项目说明基于 ROS 2 Humble，须在目标容器实际编译 |
| IsaacLab 源码 | `/home/panda/robotics_ws/isaaclab_3` |

训练环境有 torch/onnx，但当时没有 onnxruntime；MuJoCo 环境有 onnxruntime。导出工具支持 `--ort-python` 指向另一个解释器，不需要随意更改训练环境依赖。

## 3 当前训练版本

任务：`X2-V140-Prone-MultiMotion-v0`。不要误用旧 `X2-Prone-MultiMotion-v0`。

关键文件位于：

```text
x2_style_mimic/source/x2_style_mimic/x2_style_mimic/
  assets/x2_ultra_v140_cfg.py
  assets/robots/x2_ultra_v140/
  tasks/manager_based/x2_style_mimic/
    x2_v140_getup_env_cfg.py
    x2_v140_getup_env.py
    x2_getup_env.py                    # 共用环境逻辑
    agents/x2_v140_amp_cfg.py
    agents/rsl_rl_ppo_cfg.py
    mdp/getup/goal_mode.py
    mdp/getup/getup_progress.py
    mdp/getup/getup.py
    mdp/actions.py
  algorithms/amp/
    goal_model.py
    ppo_goal_window.py
    conditional_discrimination.py
    reference_pool.py
    history.py
```

当前源码参数已核对：

- 三模式任务权重 `(5, 15, 10)`，不是先前的 `(5,10,10)`。
- softplus 风格权重40，模式倍率 `(1,0.8,0.8)`，有效强度40/32/32。
- 风格权重课程关闭；它的统计 NaN 不等于训练数值爆炸。
- 三个独立 replay buffer，各250000，判别器每轮最多20次更新，单个带模式条件的判别器。
- 实际融合是独立加权：任务权重×任务项 + 风格权重×模式倍率×风格项×dt + 正则化，不是互补混合。
- RewardManager 已将任务/正则化乘dt；不要再次乘dt。
- 控制周期0.02秒，物理周期0.002秒，decimation10；回合20秒。
- 29维策略动作，31个可动关节（头部两关节不由策略输出）。
- 动作是默认角度上的位置偏移：`q_default + 0.25 * action`，随后经延迟、位置限制、目标速度限制，再由PD执行；不是直接力矩，也不是参考动作逐帧残差。
- 通信延迟按回合采样0/1控制步，即0/20ms；实机不要人为再叠加同样随机延迟。

当前参考入口：

```text
data/motions/x2_v140_proxy/motions_birth.json
data/motions/x2_v140_proxy/motions_three_modes.json
data/fallen_states/x2_v140_proxy/bank.npz
data/fallen_states/x2_v140_proxy/train.npz
```

出生比例：原始首帧30%、近邻库10%、RSI50%、仿真摔倒库9%、动态恢复库1%。AMP三个正样本池：Recovery19条、Standing1条安静站立、BalanceRecovery7条站立受扰。Recovery保留原75/25文件权重分配，受扰参考从Standing分离出去，不再在安静站立池内混采。

辅助力：高度衰减，阶段100/75/50/25/0N，初始阶段0；30%整回合零辅助，课程开启。不是持续100N站立。状态库与资产有指纹一致性检查，不要绕过检查去加载旧v1.3库。

## 4 状态机与成功判定

```text
Recovery → 基本站立条件连续0.20秒 → Standing
Standing → 本回合已成功 + 轻中度失稳连续0.06秒 → BalanceRecovery
BalanceRecovery → 持续恢复稳定0.50秒 → Standing
任意状态 → 严重失稳 → Recovery
```

- 首次成功之前禁止进入BalanceRecovery，也不累计其进入计时。
- succeeded是本回合锁存，新回合清零，任务内再跌倒保留。
- 严重失稳立即退出：根高<0.50m，或根/胸倾角>42°。
- Recovery进入Standing：根高≥0.58m，根/胸倾角≤25°，双脚支撑，线速度≤0.50m/s，角速度≤0.80rad/s，连续0.20s。
- Standing进入BalanceRecovery：根高<0.56m，或倾角>28°，或线速度>0.55，或角速度>0.90；须已成功，连续0.06s。
- 返回Standing：根高≥0.60m、倾角≤25°、双脚支撑、线速度≤0.20、角速度≤0.40，连续0.50s。
- reset现在按出生几何选择Recovery/Standing，**不是等待接触报告判断**。其Succeeded仍为0。

成功验收独立于模式：高度>0.50m、骨盆倾角<0.35rad、胸倾角<0.55rad、线速度<0.20m/s、角速度<0.50rad/s、双脚力>5N，连续3秒；膝角门控为None。成功只统计，不结束回合。

执行顺序：模式更新 → 成功统计与锁存 → 奖励 → 自动重置 → 下一次策略观测。成功后下一控制步才开放BalanceRecovery，这是有意保持时序一致。

线速度口径不同：模式使用root_link_vel_w；成功判定的root_lin_vel_w在本机Isaac版本是root_com_lin_vel_w别名。MuJoCo核心已经分开link原点速度与根COM速度。角速度为同一刚体角速度。

AMP历史积满5个真实状态且整窗口模式相同才有效；自动重置清空历史，跨状态窗口不混入对应buffer。

## 5 最新运行与历史诊断

日志目录：`x2_style_mimic/logs/rsl_rl/x2_prone_multimotion/`。

交接读取时最新运行：

```text
2026-12-08_08-52-16_v140_proxy_rsiinitfix_goalraw_task5_15_10_style40_32_32_scratch20k
```

读取时仅看到model_0.pt；不把这个快照当作之后的实时进度。后续先检查事件文件与checkpoint列表，不凭旧聊天猜当前轮数。

已验证部署样例使用的是旧运行：

```text
2026-12-07_20-08-39_v140_proxy_successgate_return25_task5_15_10_style40_32_32_scratch20k/model_200.pt
```

它是普通MLPModel、全输入归一化的早期模型，只验证链路，不是成熟起身策略。

历史诊断：12月6日三模式model_2900，在32环境随机策略回放中，Recovery→Standing23次、Standing→BalanceRecovery23次、BalanceRecovery→Standing0次；Standing平均只停0.087s，全部退出当步角速度超0.90；返回失败主要为胸倾角>15°(80.8%)、角速度>0.40(52.9%)。随后加入成功门控、返回倾角改25°。不要将此历史结果当成当前goalraw训练结果。

12月8日新增诊断/模型文件可进一步查看：
`algorithms/amp/goal_model.py`、`scripts/checks/audit_v140_successgate.py`、`audit_v140_switch_actions.py`、`check_goal_three_mode_runtime.py`。这些后续修改不全来自本部署工具开发，接手时保留并核查，不覆盖。

## 6 观测与新归一化

Actor=471维，Critic=1001维。policy465维、privileged530维、goal6维；AMP单帧175维，五帧窗口，判别器另外接三维模式。

| Actor半开区间 | 内容 |
|---|---|
| [0,15) | 根体坐标角速度，5×3 |
| [15,30) | 根体坐标重力单位方向，5×3 |
| [30,175) | 关节位置减默认角，5×29 |
| [175,320) | 关节速度减默认速度，5×29 |
| [320,465) | previous action，5×29 |
| [465,468) | Recovery/Standing/BalanceRecovery one-hot |
| 468 | enter timer归一化 |
| 469 | exit timer归一化 |
| 470 | succeeded 0/1 |

历史是**term-major**：每个观测项的五帧按旧→新展开，再拼下一项，不是五个完整状态直接串起来。每20ms更新一次，不能用五条500Hz状态代替五个策略步。首次用首个状态填满五帧；previous action初始化0。

当前clip_actions=null，last_action是上次原始策略输出，不是关节目标或反馈。若以后启用wrapper裁剪，应保存裁剪后的策略动作。

新模型类：`x2_style_mimic.algorithms.amp.goal_model:GoalMLPModel`。
其normalizer是`GoalPassthroughNormalization`，内部`physical_columns`选择非goal列，只将这些列送入EmpiricalNormalization；goal六列原样通过。分母epsilon仍来自底层EmpiricalNormalization，原环境为0.01。

新checkpoint含：
```text
goal_amp_v1.observation_normalization_version = physical_only_goal_raw_v1
```
PPO严格拒绝旧版本直接续训。导出适配应实例化原GoalMLPModel并严格load完整state，使用它的as_onnx封装，不能手工把旧全471维mean/std逻辑套到新模型上。当前没有验证该新类的ONNX导出。

坐标：root-to-world四元数约定xyzw，根重力为世界[0,0,-1]逆旋转到根体坐标；实机必须先处理IMU安装外参。

## 7 系统辨识工具

目录：`x2_policy_deploy/tools/sysid/`，完整步骤见同目录README.md。

- C++ `record_states`：臂/腿/腰、两路IMU只读采集，有界队列+后台写盘。
- C++ `joint_probe`：单关节平滑正弦；同组其他关节保持接管时角度。
- `scripts/make_config.py`：结合真实CSV名称、URDF和训练配置生成候选增益/边界。
- `scripts/run_trial.py`：同步启动采集与probe，保存有效配置。
- `scripts/analyze.py`：接收间隔、频率、序号候选异常、错误码、幅值比/相位/跟踪误差和图。
- 三组候选config默认execute=false，两个reviewed标记false。

已完成本机Jazzy编译、轨迹/CSV分析测试及独立本机ROS域模拟测试：预览不发命令、模拟轨迹执行、状态超时转阻尼、真实ROS消息写CSV。**未在机器人Humble容器验证，也未实施实机关节运动。**

active默认dq_target=0，对齐RL接口；可配置解析速度目标用于另开实验，不能混淆两种结果。反馈effort来源尚未确认，不等同于独立力矩测量。位置响应也不能唯一辨识惯性、摩擦与增益。

实际底层无命令超时自动失效保护。probe完成后继续保持初始姿态，故障时继续发送审阅过的阻尼命令；进程/通信断掉不能保证安全。Ctrl+C不是机器人急停。腿腰试验必须可靠支撑，并明确控制接管及交接。不要启动旧舞蹈RL示例控制实机。

## 8 官方实机接口

接口总览： https://x2-aimdk.agibot.com/zh-cn/latest/Interface/index.html
关节： https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/joint_control.html
传感器： https://x2-aimdk.agibot.com/zh-cn/latest/Interface/hal/sensor.html

本地消息：
`x2_policy_deploy/aimdk-extra/x2_rl_deploy/aimdk_msgs/interface/robot/`。

- command：position、velocity、effort、stiffness、damping。
- state：position、velocity、effort、error_code；数组还含组state。
- `/aima/hal/joint/{arm,leg,waist}/state`，官方标称500Hz，实际要采集验证。
- command数组arm14、leg12、waist3，左右分组顺序与策略交错顺序不同；必须显式按名称映射。
- `/aima/hal/imu/torso/state` 是**胯部**，`chest/state`是胸部。
- 两路IMU frame_id可能相同；按话题区分并使用标定外参。
- IMU时间戳按文档是机器人接收时间，不是硬件采样时间。跨电脑还需校时，不能直接相减认定通信延迟。

用户已完成机器人二开容器构建且能收到话题；当前主要在本机写代码，准备完成后再复制过去。

## 9 已完成的旧模型导出和 sim2sim

目录：

```text
x2_policy_deploy/tools/policy_contract/
  export_policy.py
  verify_onnx.py
  observation.py
  include/observation.hpp
  tests/test_observations.py
  README.md
x2_policy_deploy/tools/sim2sim/
  include/controller.hpp
  bridge.cpp
  bridge.py
  run_mujoco.py
  check_trace.py
  tests/test_core.py
  README.md
```

部署产物推荐看`artifacts/model200_contract_v3/`，v1/v2是此前迭代。v3含policy.onnx、protocol.json、defaults.hpp、normalization.npz、parity_vectors.npz、parity_report.json。导出含归一化，输入应为原始观测，不可再normalize一次。

已验证：
- 旧model_200，578组输入，PyTorch/ONNX最大动作误差2.861e-6。
- C++/NumPy观测、Isaac真实CircularBuffer历史顺序、重置检查通过。
- C++模式/成功判定对照生产Torch代码、限速/last_action、link/COM速度分离测试通过（这些是12月7日实现基线）。
- 站姿和趴地初始化分别完成3秒闭环；另有1秒扰动入口测试。
- 最终趴地轨迹：`results/model200_prone_smoke_v2/`，150步，PyTorch/ONNX实际轨迹观测最大动作误差1.907e-6。
- 旧中间模型未站稳。不能由此归因到某个唯一动力学问题，也不能把无报错当起身验收通过。

MuJoCo模型：
`x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/robots/x2_ultra_v140/mujoco/x2_v140_proxy.xml`。
配套过滤：同资产目录`assembly_filters.json`。head关节PD、动作effort_limit已纳入v3协议。

入口使用MuJoCo真值构造观测；50Hz推理、500Hz显式限力矩PD、零辅助、不额外加随机延迟；PhysX训练为隐式PD，两者不完全等效。训练随机化/辅助/早停没有完整复刻。脚底接触按最近3物理步对地力最大值。相机固定，有棋盘地面，不跟随。

原ROS控制器仍是旧示例，没有完成471维观测/状态机接管。不能把新ONNX直接塞进旧舞蹈示例并执行实机。

## 10 下一位 AI 的行动顺序

1. 核对两个Git工作区和最新run的params、模型类、checkpoint keys。不要根据run_name推断参数。
2. **先适配GoalMLPModel导出**：保留goal raw、严格load新normalizer、验证导出不更新统计；添加三模式+成功bit稀有状态测试，检查goal不会因std极小而放大。
3. **同步C++ reset规则**：按当前训练出生几何初始化Recovery/Standing；不读取过期接触力；success仍清零。让跨语言测试覆盖这一路径，旧测试不应只对update做比较。
4. 使用新goalraw中间checkpoint重新导出到新目录，重新跑数值对照；旧v3产物继续保留作为旧版本基准。
5. 再在成熟checkpoint上做MuJoCo多出生、扰动、再次起身验收；若失败先查接口与状态分布，再讨论辨识/动力学差异。
6. 准备实机状态估计：高度、根速度、脚接触尚无实机实现；actor虽不直接输入这些量，goal仍间接依赖它们。
7. 在容器测试只读采集，再做经用户审阅的单关节辨识；不要由“工具已写好”推断硬件参数已批准。
8. 最后才改原ROS控制器，接入校准、同步、ONNX、C++观测与动作链、控制权与故障交接。

用户偏好：中文说明；修改后列清文件与原因；不要反复要已授权的确认；不擅自改正在训练的配置；GUI固定镜头且带地面网格。不要反复通过堆任务/AMP权重代替定位逻辑问题。用户若要求“告诉我改哪里”就不直接改，若明确要求直接改则完成并验证。

## 11 常用命令与迁移清单

以下从外层工作目录执行，换机先替换解释器路径。

```bash
# 仓库状态（两套仓库分别检查）
git -C x2_style_mimic status --short
git -C x2_policy_deploy status --short

# 当前训练TensorBoard
conda activate env_isaaclab_6_0
tensorboard --logdir x2_style_mimic/logs/rsl_rl/x2_prone_multimotion --port 6006

# 原部署基线测试
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python x2_policy_deploy/tools/policy_contract/tests/test_observations.py
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python x2_policy_deploy/tools/sim2sim/tests/test_core.py
```

测试源码可能已被后续工作修改；通过旧基线测试不代表完成新GoalMLPModel/RSI reset适配。

建议复制：

- 本交接文档与两个仓库完整源码（含未跟踪新文件）。
- x2_policy_deploy/tools、artifacts/model200_contract_v3、results/model200_prone_smoke_v2；需要旧基线复验时另带对应model_200.pt及其params。
- 训练v1.4完整资产目录（约104MB，含USD/MJCF/source/meshes）。
- data/motions/x2_v140_proxy（约20MB）和data/fallen_states/x2_v140_proxy。
- 选定新checkpoint，以及同run的params/env.yaml、params/agent.yaml；不要只复制pt丢掉配置。
- 相关诊断JSON和TensorBoard事件文件按需复制，不必复制全部训练日志。

不应复用：本机build/install、/tmp编译产物、x86预编译aimdk消息到ARM容器。机器人上重新编译。
MuJoCo结果scene.xml写有本机绝对meshdir，换机应由runner重新生成，不要把旧scene.xml当可移植模型。检查USD/参考metadata里残留绝对路径，不要以改资产哈希的方式掩盖不匹配。

系统辨识包编译/采集/预览/执行/分析命令见tools/sysid/README.md；导出和sim2sim命令分别见各自README。尚未修复本文第1节缺口之前，旧导出命令仅用于旧MLPModel样例，不用于当前goalraw模型。
