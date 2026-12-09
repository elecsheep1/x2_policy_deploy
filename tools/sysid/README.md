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

## J. MC 左肘只读轨迹预览（2026-12-09）

`preview_mc_elbow.py` 是自研诊断工具，**没有控制发布者和执行开关**，不切换模式、不修改 PD，不更改官方 SDK。它仅订阅官方 MC 输出、手臂反馈及 MC 状态，按 MC 的现有目标生成未来上肢位置接口可能使用的手臂轨迹。输出 CSV 是未下发目标，不能用于拟合实机响应。

固定参数：左肘 ±0.01 rad、0.1 Hz、50 Hz、18 秒、3 秒五次多项式渐入/渐出；其余 13 个手臂目标沿用捕获的 MC 目标位置，而非有重力下垂误差的实测位置。完整轨迹首尾回到捕获目标。检查官方 URDF 的全部手臂原始边界，左肘另留 0.05 rad 裕量，不改现有候选配置。MC 模式允许 `JOINT_DEFAULT` 或 `UPPERBODY_REMOTE_SPLIT`，仅用于预览；这不意味着两种模式都能执行上肢接口指令。

先部署脚本，再在已加载 ROS 和 aimdk_msgs 的容器中运行。`URDF_V140` 必须指向已经核对的官方旗舰焕新版 v1.4 模型，不能使用机上旧 v1.3 代替：

```bash
# URDF_V140=/实际路径/已核对的X2-Ultra-v1.4.0.urdf
FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/x2_sysid_udp_only_20261209.xml \
python3 /home/agi/x2_sysid_ws/src/x2_sysid/scripts/preview_mc_elbow.py \
  --urdf "$URDF_V140" \
  --output "/home/agi/x2_sysid_ws/data/mc_elbow_readonly_$(date +%Y%m%d_%H%M%S)"
```

工具要求 0.5 秒稳定 MC 目标，以及唯一、名称以 `mc_ros2_node` 开头的现有手臂指令发布者。节点名称检查用于误操作诊断，不是身份认证。状态/指令接收年龄超过 100 ms、MC 状态年龄超过 1 秒、关节错误、反馈超出模型边界、模式/MC 目标/增益/发布者变化都会结束预览。这里的年龄基于本进程收到回调的单调时间，不能证明传感器采样或消息生成时间同样新鲜。

输出 `summary.json` 和 `preview_arm_targets.csv`；检查 `completed=true`、`command_messages_published=0`。CSV 同时记录计划时间与实际观察时间，不对 Python 定时精度作实时保证。本机虚拟 ROS 测试覆盖正常完整预览、手臂目标不变性、轨迹范围、非法输入、断流和模式/发布者/目标/增益变化：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B tools/sysid/tests/test_mc_elbow_preview.py
```

**尚未开放实机发送。** SDK 的 `UpperBodyCommandArray` 同时包含 `head_pos`、`arm_pos`、`hand_sub_mode`、`hand_pos`。官方消息仅定义手部模式 1/2/3，没有 `HAND_NONE=0`；不能把未定义的 0 或空/零手部目标当作“保持手不动”。主动版本仍需先确认 URS 模式接管流程及手部目标保持方式，补齐对应验证，再单独确认实际运动。本预览成功不能代替上述确认，也不是 HAL PD 系统辨识。

## K. MC 原姿态接管检查（实际运行库核实后，2026-12-09）

机上 URS 接收库在 `BuildInternal` 中拒绝手部子模式 0。子模式1要求2个手部值。`WriteHandsFromCommand` 的子模式1分支检查运行配置中的左右手状态；当前两侧均为 NONE 时跳过该侧夹爪目标更新。因此此检查仅允许新鲜手部反馈为左右类型0且数组为空；**不适用于已连接的手部**。`hand_sub_mode=1, hand_pos=[0,0]` 不是通用的“保持手不动”编码，必须与当前固件实现和 NONE 配置一起使用。

另一个重要修正：官方上肢模块会写入自己配置的手臂增益（本机全部 Kp=40、Kd=2）。当前未收到上肢指令时仍保留先前增益，不能用只读预览中的增益推断接管后的值。自研脚本虽不直接指定 PD，发送上肢指令仍可能触发官方 MC 更换 PD，身体实际姿态可能因此调整。

新工具 `check_mc_baseline.py` 默认只读。显式添加 `--send-baseline` 才发送3秒、50Hz的真实上肢基准消息，全部14个手臂目标保持捕获的 MC 目标，头部在 URS 下不生效，不包含左肘轨迹。工具不创建HAL控制发布者，不切模式，不修改SDK或MC配置。

容器中的准备目录：`/home/agi/x2_sysid_ws/mc_preview_20261209_01`。运行前加载ROS与aimdk_msgs。只读检查：

```bash
BASE=/home/agi/x2_sysid_ws/mc_preview_20261209_01
FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/x2_sysid_udp_only_20261209.xml \
python3 -B "$BASE/check_mc_baseline.py" \
  --urdf "$BASE/X2-Ultra-v1.4.0.urdf" \
  --output "/home/agi/x2_sysid_ws/data/mc_baseline_preflight_$(date +%Y%m%d_%H%M%S)"
```

现场人员确认双脚承重、吊架防跌落保护、手柄可接管后，真实基准接管测试在相同命令上添加 `--send-baseline`，使用新输出目录。此测试会改变官方MC使用的增益，不能称为“不会运动”。脚本监测命令目标变化、实测角变化（超过初始0.08rad中止）、关节错误、状态新鲜度、手部连接变化、其他控制发布者，以及非预期增益。故障停止发送不能保证清除MC保存的最后命令或恢复原增益，**Ctrl+C也不是急停**；异常时由现场人员使用既有手柄接管流程。正常结束后现场人员切回SD并核对模式，再进行下一项测试。

验收必须同时满足 `completed=true`、`acceptance_confirmed_by_gain_transition=true`、发送150条且轨迹振幅为0。已处于40/2时工具会拒绝真实发送，因为此时无法靠增益变化证明本次接收。观察到40/2并保持至少10个检查周期，是当前实现“MC确实处理了本次上肢指令”的证据；它不验证未来非零轨迹的跟踪，也不验证消息停止后的恢复。

本机模拟测试：`PYTHONDONTWRITEBYTECODE=1 python3 -B tools/sysid/tests/test_mc_baseline.py`。

## L. 第一轮实际响应与0.01rad诊断（2026-12-09）

第一轮成功执行的v2记录：`elbow_small_v2_20261209_183054`。351条观测、约7秒，MC目标从-1.20000005到-1.20500005再返回，但左肘实测位置全程为-1.1785597801，只有1个唯一值。命令链确认不等于执行器已产生运动，当前不能据此拟合跟踪带宽或判定静摩擦根因。记录已备份到 `results/sysid_20261209/elbow_mc_trials_20261209`，分析见其中analysis.json。

`trial_mc_elbow_small_v3.py`使用0.01rad单次五次多项式弯曲再返回，仍为1秒原姿态接管、5秒运动、1秒原姿态保持。只改变左肘目标；官方MC增益仍为40/2。默认只读，显式--execute才会运动。所有既有检查保留，新增反馈序号连续100ms不前进即停止发送。CSV补录MC实际左肘目标、位置、速度、effort、错误码、消息头时间、序号、接收年龄及增益。

本轮属于诊断试验；不能预设增加到0.01rad必定克服静摩擦或证明模型正确。summary中的`elbow_position_changed`仅表示反馈位置范围达到0.0004rad，不能单独证明完整动态跟踪或排除噪声。`acceptance_confirmed_by_target_tracking`仍指MC输出目标跟随，不是物理关节跟随。

模拟测试：`PYTHONDONTWRITEBYTECODE=1 python3 -B tools/sysid/tests/test_mc_elbow_small_v3.py`，9项通过，覆盖增益已就绪、拒收指令、反馈序号冻结、状态断流、非预期增益、位置异常和有/无位置响应。机器人容器准备目录下已部署同名v3脚本，未自动进行实机运动。

## M. 同幅度延长保持检查 v5

`trial_mc_elbow_small_v5.py`只改变v4的时序：原姿态3秒，4秒平滑弯曲0.02rad，峰值保持3秒，4秒返回，原目标保持5秒，总计19秒、50Hz、951条。MC增益继续40/2，其他手臂目标不变，所有限位/反馈新鲜度/序号/手部NONE/发布者/异常变化保护保留。默认只读；现场显式--execute才发送实际运动指令。不自动切模式、调增益或修改官方SDK。

目的：观察峰值保持时是否继续爬行、返回后残余是否减小，并与v4比较。`completed=true`表示程序流程完成；`acceptance_confirmed_by_target_tracking`仅证明MC输出目标响应，`elbow_position_changed`只表明位置发生可测变化，均不能单独代表物理关节完整跟踪。10项本机虚拟ROS测试通过。

使用同一容器准备目录中的v5脚本，先现场进入URS，执行一次后回SD；不要自动连续重复。切换SD不一定清除已保存的上肢目标，下一轮脚本会重新读取当前MC基准；跨轮比较必须保留summary中的基准与起始实测位置。

## N. 伸肘方向对照 v6

`trial_mc_elbow_extend_v6.py`与v5时序、幅度、MC增益及保护一致，只把左肘目标偏移从-0.02rad改为+0.02rad，即从约-1.20rad伸到-1.18rad，再返回。时序：原目标3秒、伸肘4秒、保持3秒、返回4秒、原目标保持5秒，总计19秒、50Hz、951条。

伸肘方向额外检查目标最大值与官方URDF上限之间保留0.05rad。仍要求URS/status100、唯一官方MC HAL发布者、没有其他上肢发布者、两侧手类型NONE且数组为空；保留100ms接收年龄/调度停顿/序号停滞及实测0.08rad异常变化停止条件。不修改SDK、MC配置，不自动切模式。

本机10项虚拟ROS测试通过，覆盖默认只读、原增益或已40/2、MC拒收、序号冻结、断流、错误增益、异常位移和手部变化；951个目标点已用官方v1.4模型核对限位。脚本已以独立文件部署到容器`/home/agi/x2_sysid_ws/mc_preview_20261209_01/trial_mc_elbow_extend_v6.py`，未启动实机运动。无需重新编译Python脚本；旧版本保留。

现场先切URS、确认姿态平稳后执行一次，正常结束回SD。不能自动连续循环或把程序完成当作物理完整跟踪。比较双向表现时必须核对summary中的起始实测角度、目标基准和增益，重力与运动历史可能影响比较。
