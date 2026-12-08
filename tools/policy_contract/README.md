# v1.4 Success-gated actor 部署观测协议与 ONNX 对照

这一阶段只负责离线导出、观测拼接和数值一致性；没有机器人 publisher，不改正在运行的训练。
模型必须是 471 输入、29 输出的成功门控三模式 actor。不要把旧 469/470 模型送进此接口。

## 输入协议

固定 float32 `[1,471]`，输出 float32 `[1,29]`。输入名 `obs`，输出名 `actions`。

| 半开区间 | 数据 | 排列 |
|---|---|---|
| `[0,15)` | 根部体坐标角速度 rad/s | 5帧×3，旧→新 |
| `[15,30)` | 根部体坐标重力单位方向 | 5帧×3，旧→新 |
| `[30,175)` | q - default_joint_pos，rad | 5帧×29，旧→新 |
| `[175,320)` | dq - default_joint_vel，rad/s | 5帧×29，旧→新 |
| `[320,465)` | previous action | 5帧×29，旧→新 |
| `[465,468)` | 三模式 one-hot | Recovery / Standing / BalanceRecovery |
| `468` | enter_s / 当前进入计时阈值 | BalanceRecovery 用 balance_return_duration_s，其他模式用 enter_duration_s；clamp[0,1] |
| `469` | exit_s / balance_enter_duration_s | clamp[0,1] |
| `470` | 本回合成功锁存 | 0/1 |

**是 term-major，不是 frame-major。**每项完整五帧拼好之后再拼下一项。goal 没有历史。
五帧以50Hz策略周期更新，不是五条500Hz反馈。第一次输入后重复填满五帧；reset 时清理历史和 previous action。
`commit_action` 在推理后调用，下一次 build 才观察到这个动作。reset 后 previous action=0。
当前 clip_actions=null，last_action 是原始 actor 输出，不能替换为缩放后角度、限速后角度或电机反馈。
若未来启用 wrapper clip_actions，commit 必须保存 wrapper 裁剪后的策略动作，协议会记录该配置。

## 坐标与状态来源

- q/dq 必须按导出的 protocol.json 的 `policy_joint_names` 重排。禁止直接用 ROS 分组或消息数组下标代替。
- 根部角速度是 pelvis/root body frame。厂家 IMU 需要先应用外参；不能仅因为 frame_id=base_link 就当作模型根坐标。
- 重力单位方向：将世界 `[0,0,-1]` 用 root-to-world 四元数逆旋转到根坐标。参考函数要求 xyzw、近单位四元数。
- 训练时的人工观测噪声不在部署时再次添加。
- goal 来自实机状态机。必须提供根高、根线速度、脚接触等估计，不能伪造为仿真真值。
- succeeded 是当前任务/回合锁存状态；首次稳定成功后置1，任务内跌倒保留，新任务reset清0。
- 状态机更新先于成功统计：成功标记本步更新，下一步才允许进入BalanceRecovery，与训练一致。
- builder 只接收已经计算好的模式/计时器/成功标签，不会替你实现或验证实机状态估计。

## 归一化与动作

ONNX 已内嵌训练归一化：`(raw - saved_mean) / (saved_std + 0.01)`，epsilon 来自当前 RSL-RL 实例并写进协议。
**给ONNX喂原始471维观测，绝对不要再做一次归一化。** normalization.npz 仅用于核验。
导出确定性 actor，不采样策略 std；不导出 critic、AMP 判别器或辅助力。

输出是动作偏移，不是力矩，也不是最终q_target。
下游需要：wrapper动作裁剪（若配置）→ default+scale*action → 通信链路 → 硬限位与目标限速 → PD。
训练通信延迟随机化不应在实机人为再加一次。部署参考额外延迟默认0；需要辨识真实链路。
目标每步最大变化：velocity_limit * target_velocity_fraction * 0.02。
限速器初始目标必须是接管时实测q，不能直接设为默认站姿。
protocol 中 hard_lower/upper_urdf 来自URDF，尚需sim2sim时对照实际Isaac articulation limits，不能当实机批准限位。

## 导出

在外层工作目录 `/home/panda/robotics_ws/x2_style_mimic` 执行（替换checkpoint与新output）：

```bash
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python \
  x2_policy_deploy/tools/policy_contract/export_policy.py \
  --checkpoint x2_style_mimic/logs/rsl_rl/x2_prone_multimotion/2026-12-07_20-08-39_v140_proxy_successgate_return25_task5_15_10_style40_32_32_scratch20k/model_200.pt \
  --output x2_policy_deploy/artifacts/model200_contract_v2 \
  --urdf x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/robots/x2_ultra_v140/source/X2-Ultra.urdf \
  --ort-python /home/panda/miniconda3/envs/mujoco/bin/python
```

导出器仅从 checkpoint 同目录 `params/env.yaml` 与 `params/agent.yaml` 读取配置，不用正在编辑的环境配置。
原actor严格load全部参数，使用RSL-RL官方as_onnx封装，固定batch1、opset17，包含归一化。
配置的tuple/slice YAML标签通过显式安全构造器解析，不使用unsafe_load。
仅处理本地可信checkpoint（torch.load需要加载原训练结构）。
`--ort-python` 可使用与导出不同的Python环境；这里训练环境有torch/onnx，mujoco环境有onnxruntime，没有修改两边依赖。
已有输出目录不覆盖。新checkpoint使用新目录。

输出：
- policy.onnx：确定性actor，含归一化。
- protocol.json：关节顺序、默认角/速度、增益、动作链路、布局、阈值、配置/模型SHA256。
- defaults.hpp：供C++参考的默认角/速度数组。
- normalization.npz：用于审计，不要再用于输入归一化。
- parity_vectors.npz：原始观测与PyTorch动作基准。
- parity_report.json：ONNXRuntime比对结果，只有实际验证通过才会生成。

中间model_200仅验证接口，不是可部署策略。

## C++ 拼接参考

`include/observation.hpp` 不依赖ROS/Eigen，使用std::array；构造时传defaults及三个计时阈值。

```cpp
#include "observation.hpp"
#include "defaults.hpp" // 使用本次导出目录中的文件

x2_policy::ObservationBuilder builder(
    x2_policy::q_default, x2_policy::dq_default,
    0.20f, 0.50f, 0.06f);
// 每20ms一次：
// auto raw = builder.build(omega_b, gravity_b, q, dq,
//     mode, enter_s, exit_s, succeeded, monotonic_timestamp_ns);
// 将raw直接送ONNX，不再normalize。
// 推理后：builder.commit_action(action_after_wrapper_clip);
```

相同函数重复调用会追加历史，不能在一个策略tick内为日志再build一次。
检测输入过期/长时间跳帧后应进入明确的停用/重置流程，不能继续用旧状态推理。
当前C++实现是参考组件，尚未改造原controller的观测、模式机和动作限速链路；不要直接把ONNX放进旧舞蹈示例运行。

## 验证

```bash
/home/panda/miniconda3/envs/env_isaaclab_6_0/bin/python \
  x2_policy_deploy/tools/policy_contract/tests/test_observations.py

/home/panda/miniconda3/envs/mujoco/bin/python \
  x2_policy_deploy/tools/policy_contract/verify_onnx.py \
  x2_policy_deploy/artifacts/model200_contract_v2
```

测试包括：
1. 与本机Isaac真实CircularBuffer实现对比五帧排列与reset。
2. C++与NumPy多帧/模式/成功标签/reset拼接一致性。
3. xyzw重力转换与异常输入。
4. 官方actor封装与原actor输出一致；ONNXRuntime与PyTorch对照。

Isaac源码缺失时相关测试会skip，不能将skip当作Isaac一致性验证。
parity当前使用合成观测和normalizer附近的数值探针，不是实际机器人或完整仿真观测。
后续应采集真实sim2sim观测，保存obs/actions到同结构npz，用`verify_onnx.py --vectors FILE`复验。
本机CPU耗时不等于实机端到端控制延迟，不含ROS、驱动、数据同步。
