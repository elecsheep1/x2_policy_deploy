# X2 系统辨识工具（本机准备，容器执行）

本包独立于 RL 控制器。C++ 节点只依赖 ROS 2、aimdk_msgs、sensor_msgs；Python 离线工具需要 numpy、PyYAML，可选 matplotlib。

- `record_states`：只订阅臂/腿/腰和胯/胸 IMU，CSV 后台写盘。
- `joint_probe`：一次选一个关节；整组其他关节保持接管时姿态。默认 PREVIEW，不创建命令 publisher。
- `make_config.py`：依据实际采集名称顺序、v1.4 URDF/训练增益生成候选配置。
- `run_trial.py`：同时启动采集与试验，保存实际配置。
- `analyze.py`：频率/间隔、序号异常、错误码、噪声、幅频/相频及跟踪图。

## A. 编译和转移

可以把整个 `x2_policy_deploy/tools/sysid` 复制到机器人容器 `x2_rl_deploy/x2_sysid`。不用复制 build/install；在目标容器重新编译：

```bash
cd /容器内实际路径/x2_rl_deploy
source /opt/ros/humble/setup.bash
colcon build --packages-up-to x2_sysid --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

若源码仍放在 tools/sysid，也可用 `colcon list` 确认被发现。不要同时放两份同名包。

本机使用 Jazzy 编译与模拟消息测试；Humble 目标环境仍需编译和订阅检查。不会通过“本机编译成功”声称硬件控制语义已验证。

## B. 只读基线采集（60 秒）

机器人使用已有支撑/稳定状态；不启动示例 RL 控制器。沿用已能收到真实话题的 ROS 环境。

```bash
ros2 topic info /aima/hal/joint/arm/state --verbose
ros2 run x2_sysid record_states --ros-args \
  -p output:="$HOME/x2_sysid/passive_001" -p duration_s:=60.0
cat "$HOME/x2_sysid/passive_001/summary.txt"
```

五个话题都应有消息，write_failed=0，queue_dropped=0。检查发布者，避免混入 MuJoCo。
记录器用接收单调时钟、墙钟和原消息时间/序号；不会将消息时间直接视为硬件采样时间。
胯部 IMU 是 torso，胸部是 chest；两个 frame_id 不足以区分安装位置。

## C. 离线分析

可以把采集目录复制回本机分析，不要求机器人安装绘图库。

```bash
python3 scripts/analyze.py ~/x2_sysid/passive_001
```

关节 CSV 每消息多行，分析器按 receive_steady_ns 去重计算消息频率。关节序号间断只是候选通信异常，必须先核实生产端序号语义。静态标准差要在确实静止的片段解释。

## D. 根据实际名称生成候选配置

这一条通常在本机执行，把 passive_001 复制回来即可。以下相对路径从 **x2_policy_deploy/tools/sysid** 出发。先在 CSV 中确认你要测试的确切关节名字；不要猜名字。

```bash
python3 scripts/make_config.py \
  --states ~/x2_sysid/passive_001 \
  --group arm \
  --joint left_elbow_joint \
  --asset-cfg ../../../x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/x2_ultra_v140_cfg.py \
  --urdf ../../../x2_style_mimic/source/x2_style_mimic/x2_style_mimic/assets/robots/x2_ultra_v140/source/X2-Ultra.urdf \
  --output config/arm_elbow_candidate.yaml
```

若机器人名字是 left_elbow（无 _joint），用实际名称；生成器仅在 URDF 查询时兼容后缀。完整关节数组顺序来自真实 CSV，执行前还会逐项对照实时消息。

**候选值不是实机批准值。**kp/kd 来自训练；位置边界是 URDF 内缩 0.05 rad；速度/effort 阈值是初始候选（min(0.5, URDF速度*0.1)、min(20, URDF力矩*0.25)）；fault_damping 候选来自训练 kd。必须根据厂家允许值、姿态/负载和当前控制模式逐关节核对，不能直接认定安全。特别是反馈 effort 可能是估算量，不等于独立力矩传感器。

检查配置：
- `joint_names/kp/kd/lower/upper/velocity_max/effort_max/fault_damping` 必须完整覆盖该组。
- 当前姿态、目标振幅范围都必须落在审阅边界内。
- `velocity_max` 同时检查实测速度和轨迹最大速度上界。
- `tracking_error_max` 是整组最大允许误差，包含非运动关节。
- 设置 `gains_and_limits_reviewed: true` 代表你已逐项核对。
- 设置 `supported_and_reviewed: true` 代表可靠支撑、该组已允许接管、其他组处置和退出/交接方案均已准备好。

没有硬件零位/控制语义验证之前，不启用执行。不要用整组零值替代未填写参数。

包内也提供 `config/arm_v140_candidate.yaml`、`leg_v140_candidate.yaml`、`waist_v140_candidate.yaml`。这些使用 URDF 名称和官方分组顺序，若实时名称不一致会拒绝执行；推荐仍用实际 CSV 重新生成。它们默认 execute=false、两个 reviewed=false，绝不是实机批准参数。

## E. PREVIEW：读取真实状态，但不发命令

从源码包目录执行（所有输出目录必须不存在）：

```bash
python3 scripts/run_trial.py \
  --config config/arm_elbow_candidate.yaml \
  --output "$HOME/x2_sysid/elbow_preview_001"
```

预览会等待状态，基于当前姿态生成轨迹，验证名字/范围，写 commands.csv，但 `executed=0`。 初始化数值检查失败时会一次列出该组全部发现的问题，包括关节名、当前位置和配置边界（边界不含端点），不会通过裁剪或放宽限位继续。`result.txt` 记录 `execute` 和 `command_messages_published`；PREVIEW 的发送计数必须为 0。初始化拒绝时的轨迹 CSV 可能只有表头。纯 PREVIEW 允许已有命令 publisher（例如保持姿态的官方 MC）继续运行，只报告其数量，不创建命令 publisher、不接管控制权；主动执行仍会因其他命令 publisher 拒绝接管。不能随便停止负责全身支撑的厂家控制器，该冲突检查也不能替代厂家控制权限切换。

### probe 的接收与控制执行隔离

状态订阅使用独立 callback group 和独立单线程 executor；500 Hz 定时器仍由主 executor 串行执行。
接收回调只保留不可变消息指针、接收单调时间和计数；定时器通过短锁读取一致快照，再在锁外复制状态并检查。
接收线程异常会触发现有拒绝/故障处理；退出时先取消并 join 接收线程，再保存日志与最终计数。
`result.txt` 的 `state_execution=dedicated_executor` 标记这一版本。100 ms 默认超时、控制循环停滞检测、QoS、限位与发布条件均未改变。
这降低定时器挤占订阅回调的可能，不保证消除 DDS 或系统调度延迟，也不证明消息源时间的新鲜度。

### 超时诊断

故障时会打印 `Timing snapshot`，并在 `result.txt` 保存状态回调数量、最大接收间隔、最大 tick 间隔、最大状态年龄，以及故障时的状态年龄、tick 间隔、最后状态序号和接收单调时间。
所有间隔均是本进程回调/调度口径，不是硬件采样或纯网络延迟。故障时两个单调时间可与同机记录器 CSV 对齐。
诊断不放宽 `state_timeout_s`，不改变故障处理或发布条件。PREVIEW 仍不创建命令发布者。

### 接收故障抓取与订阅深度对照（只读）

`diagnose_receive.py` 强制 `execute=false`、`preview_only=true`，只启动自定义 probe 和可选的五话题录制器；不切换 MC 模式、不创建关节命令 publisher。可以在官方 MC 已稳定站立时使用，运行前先按官方流程确认状态。本工具不负责使机器人站立，也不授予无支撑主动控制许可。

```bash
# 容器中先 source ROS、官方消息包及自定义工作区。
python3 scripts/diagnose_receive.py --config config/arm_v140_mc_preview_only.yaml \
  --depth 100 --output "$HOME/x2_sysid_ws/data/receive_depth100_$(date +%Y%m%d_%H%M%S)"
# 上一次结束后再做 depth=1，使用新目录；不要同时启动两组。
python3 scripts/diagnose_receive.py --config config/arm_v140_mc_preview_only.yaml \
  --depth 1 --output "$HOME/x2_sysid_ws/data/receive_depth1_$(date +%Y%m%d_%H%M%S)"
# 加 --standalone 省略录制器，与组合运行对照。
```

`receive_diagnostics=true` 时，接收 executor 增加 10 ms 心跳定时器；回调入口/出口时间、线程 TID、阶段和最近 16384 条消息的序号、header/meas 时间保存在内存。CSV 格式化与文件输出仅在故障/退出时进行，不在接收回调中进行。心跳是 executor 的执行证据，不等于 DDS 数据成功到达；诊断本身也会改变少量调度行为。

故障时保存 `probe/fault_receiver.txt` 和 `fault_receive.csv`，建立 `fault.ready` 标记，然后**仅只读诊断**暂停主回调 4 秒，保持接收 executor 存活。父脚本先保存 `/proc` 各线程的状态、等待位置和调度计数到 `threads_before_gdb.json`，再尝试 GDB 的全部线程调用栈。`gdb_status.txt` 明确记录是否观察到回溯；容器未安装 GDB 或 ptrace 被禁用时只有可用的 `/proc` 证据，不会自动安装软件或修改系统权限。

仅此诊断进程通过 Linux PR_SET_PTRACER 允许启动它的父进程及其后代抓栈，不开放给任意进程。GDB 附加会短暂停住测试进程；主线程位于诊断等待是预期行为。快照是检测后取得，不能保证接收线程仍停留在故障发生瞬间的位置。原始故障时状态单独冻结在 fault_receiver.txt；退出时另有 final_receiver.txt/final_receive.csv，便于观察恢复。不要把 GDB 暂停造成的间隔当作原始故障。

`state_depth` 仅接受 100/1；主动执行拒绝诊断或非默认深度。默认的控制逻辑、100 ms 超时、QoS 可靠性/持久性、增益和限位不变。源时间戳来自发布端，不能直接用另一时钟的 steady_ns 相减；保存的是原始时钟口径。深度100约对应500 Hz的200 ms历史容量，既不保证交付，也不证明新鲜度。`max_receive_gap_ms` 仍只统计已完成的回调间隔，末尾静默须结合 fault_state_age_ms 看。

本机构建时建议 `-DCMAKE_BUILD_TYPE=RelWithDebInfo`，保留调用栈符号。回归测试仅在隔离本机域运行：

```bash
python3 tests/test_receive_diag.py --bin-dir /实际install路径/x2_sysid/lib/x2_sysid
```

### 官方 MC 保持姿态时的只读预览

`config/arm_v140_mc_preview_only.yaml` 专用于官方 MC 保持姿态时的左肘轨迹预览。
仅左右肩 roll 使用官方 v1.4 URDF 原始位置边界，其他边界、增益与左肘轨迹保持原候选配置不变。
这是非运动肩部的只读诊断范围，不是实机主动控制许可；不使用此配置评估主动控制所需的肩部余量。
该配置设置 `preview_only: true`、`execute: false`，两个 reviewed 标志均为 false。
启动脚本与 C++ 节点都会拒绝此配置的主动执行（即使 reviewed 被改成 true），拒绝发生在创建命令 publisher 前。
仍会检查全组状态、边界、速度、effort 和轨迹，越过官方模型边界也会拒绝。

```bash
python3 scripts/run_trial.py \
  --config config/arm_v140_mc_preview_only.yaml \
  --output "$HOME/x2_sysid/elbow_mc_preview_001"
```

## F. 真正执行：先单关节小幅慢速

核对配置中的两个 reviewed 标记后执行：

```bash
python3 scripts/run_trial.py \
  --config config/arm_elbow_candidate.yaml \
  --output "$HOME/x2_sysid/elbow_exec_001" \
  --execute
```

默认：500Hz 下发，0.02 rad 振幅，0.25Hz，2秒保持 + 2秒渐入 + 12秒测试 + 2秒渐出。`analytic_velocity_target: false` 时 dq_target=0，与当前 RL 部署形式一致；若要做带解析速度前馈的独立对照，可设为 true，但不能与默认实验混为一谈。

**测试完成不会立即结束主动节点，而会继续保持接管时姿态。**先完成受控交接，再结束进程。不要认为 Ctrl+C 会让机器人自动断力/安全站立。

故障：状态过期、时间间隔过大、名字/错误码/边界异常、其他 publisher、写盘异常触发整组 kp=0、dq_target=0、effort=0、使用审阅过的 fault_damping 的阻尼命令，节点继续发送。对于承重关节阻尼不等于站稳，所以必须可靠支撑。

ROS/DDS/进程/主机崩溃时，这个软件不能继续发阻尼。官方接口无命令超时保护；必须有独立的硬件急停/支撑/交接方案。不能把本工具的检测称为硬实时 watchdog。

## G. 分析一次主动测试

```bash
python3 scripts/analyze.py ~/x2_sysid/elbow_exec_001/states \
  --commands ~/x2_sysid/elbow_exec_001/probe --plot
```

输出 analysis.json 和 tracking.png，报告位置误差、目标/反馈基频幅值比、相位、拟合残差。必须从同一台主机采集：send_steady_ns 与 receive_steady_ns 才可对齐。PREVIEW 不做响应辨识。相位滞后包含控制器、接收/执行/传感链路，并有单频相位歧义，不能直接当纯通信延迟。

## H. 到现场建议完成的测试清单

每一步验收后再进入下一步，不自动跨关节/提频率：
1. 被动静态60秒：关节映射、IMU、噪声、频率、空洞。
2. 支撑下单关节 PREVIEW，确认目标和实际姿态。
3. 单关节0.02rad/0.25Hz，一次完成渐入/稳态/渐出。
4. 看误差、振荡、反馈effort和错误码，确认后测试0.5Hz、1Hz，每次使用新目录；若12秒不够至少采2周期。
5. 相同关节换两种允许姿态/负载；改变一次kp或kd做对照，幅度与频率先保持相同。
6. 重复髋/膝/踝/腰等代表关节；腿腰必须承重卸载与整机支撑到位。
7. 回仿真复现同一轨迹，比较幅值、相位、超调/稳态误差。数据拟合与验证使用不同轨迹。

不要在陌生接口上一次自动跑遍全身。这里“一次准备齐全”是工具齐全，不是自动批准所有动作。

## I. 本机测试

```bash
g++ -std=c++17 -pthread -I include tests/test_core.cpp -o /tmp/x2_sysid_core
/tmp/x2_sysid_core
python3 tests/test_analysis.py
```

模拟 ROS 测试在独立本机域运行，发布假状态/接收假命令，不允许连接机器人：
```bash
python3 tests/mock_integration.py --bin-dir /实际install路径/x2_sysid/lib/x2_sysid
# 可选 --concurrency-bin /本机构建的/test_probe_concurrency
# 该测试二进制故意阻塞控制回调 350ms，必须仅在隔离本机 mock 中运行。
```
