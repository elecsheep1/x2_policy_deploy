> 2026-12-10：整机主入口已改为 `../x2_official_fullbody/`，直接适配官方控制器。本目录保留单关节实验与旧交接模型，不再继续扩展为另一套整机框架。

# X2 RL Deployment 单关节实验分支

后续部署统一参考官方 **X2 RL Deployment**，不用 Sim + MC 作为部署主链路。官方入口：[使用说明](https://x2-aimdk.agibot.com/zh-cn/latest/rl_contents.html)。

## 当前已完成

- `upstream_snapshot/`：来自仓库现有官方 `aimdk-extra/x2_rl_deploy/x2_rl_deploy_controller` 的代码/配置参考副本，逐文件来源及SHA256见 `provenance.json`。原官方文件未改。没有复制或启动舞蹈ONNX。
- 快照含 `COLCON_IGNORE`，禁止将其误作已适配的全身控制器构建/启动。它保留官方状态机、HAL接口与PD字段映射供后续改造审阅。
- `config/pd_compare.yaml`：自研实验配置，左肘Kp40/45，Kd2，幅度0.02rad，默认硬件禁用。
- `scripts/sim_pd_compare.py`：仅MuJoCo、无ROS/网络/实机发布者。复用官方PD增益语义，计算 `kp*(target-position)-kd*velocity`；不是官方C++程序本身的集成测试。

## 离线运行

依赖Python、MuJoCo、NumPy、PyYAML。官方v1.4模型及网格应先单独取得，当前参考文件不属于本目录快照。

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B tools/x2_pd_deploy/scripts/sim_pd_compare.py \
 --model /实际路径/X2_URDF-v1.4.0/X2-Ultra.xml \
 --output /新建结果目录
```

本次结果在 `results/pd_offline_20261210_01`。两组均完成：40/2最终误差-0.04399rad，45/2为-0.03932rad。仅用于离线流程比较，不能据此宣布实机45/2更好。

假设与限制：固定基座、其他关节约束、官方模型摩擦/惯性未标定；无重力前馈；3Nm仅为离线软件限幅，不是已验证硬件安全限值；姿态并非完整实机姿态重建。仿真不验证真实DDS、控制权交接、进程死亡保护或手柄接管。

## 下一阶段

在独立分支中适配官方C++控制入口：先禁止RL/舞蹈及全身默认姿态跳变，明确仅受控关节的PD对照；审查全身失能后的支撑和控制责任；实现唯一HAL发布者、状态新鲜度及序号检查、独立监督、持续回退和退出交接。此阶段未完成前，不启动真实HAL控制。

本轮未连接机器人、停止MC、修改官方SDK或调整实机增益。用户现场确认支撑、当前模式与手柄可用后，仍须单独启动经过审阅的实机测试。

## C++入口与独立监督：已完成的仿真进程验证

`ros_adapter/` 是参考官方RL Deployment PD字段映射、零力矩/阻尼/位控语义编写的精简C++实验入口，不是完整RL部署器，也没有启动原官方控制器。没有ONNX、舞蹈、手柄模式触发或全身目标跳变。

同一可执行程序以两种角色分别运行：

- 控制器：读取私有仿真手臂状态，捕获初始角，19秒内仅对左肘生成-0.02rad轨迹；只发`/x2_pd_lab/arm/proposal`。左肘Kp可选40/45，Kd2；其他关节40/2并保持捕获位置。轨迹结束持续保持初始目标，不能当作自动安全退出。
- 监督器（默认角色）：唯一发布`/x2_pd_lab/arm/command`，以500Hz验证提案身份、限位、允许的增益、零前馈、时间戳与序号，以及反馈新鲜度、反馈序号、0.08rad异常位移、竞争发布者和自身调度间隔。100ms超时进入锁定的Kp0/Kd2阻尼输出；控制器重启不能自行解除锁定。

节点只允许`/x2_pd_lab/`前缀，拒绝实机话题重映射；未实现/开放实际HAL输出或官方MC停启操作。`elbow_kp`只属于此自研节点，不是官方MC运行时参数。

### 可复现本机构建

ROS2 Humble、colcon、标准rosidl生成依赖需预先安装。仅在开发机运行，不在机器人运控板运行：

```bash
python3 tools/x2_pd_deploy/scripts/create_mock_workspace.py /tmp/x2_pd_lab_new_workspace
source /opt/ros/humble/setup.bash
cd /tmp/x2_pd_lab_new_workspace
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
# 以下测试路径指向本仓库绝对路径，输出必须为新目录
python3 /本仓库/tools/x2_pd_deploy/tests/test_ros_processes.py \
 --binary install/x2_pd_lab/lib/x2_pd_lab/pd_lab \
 --output /新的测试结果目录
```

测试强制`ROS_DOMAIN_ID=219`与`ROS_LOCALHOST_ONLY=1`，使用假状态，不连接机器人。本机已验证单关节45/2目标与其他13关节不变、控制器退出回退、故障锁定、断流回退及实机话题映射拒绝。结果见`results/pd_process_checks_20261210_02`及`results/pd_process_checks_20261210_sigkill`；最后一组强制SIGKILL控制器，避免依赖正常退出回调。

### 尚未完成的实机验收

本轮是ROS进程/协议测试，未把MuJoCo闭环与这两个ROS进程串联。之前离线MuJoCo PD比较是另一项数值检查，不能混称为整个部署链通过sim2sim。

监督器本身死亡、主机掉电、DDS完全失效仍无法由该进程保证回退；实机HAL没有命令自动失效保护。还需独立外部监督/硬件接管、官方MC所有权交接、其他关节与整机支撑责任、实测速度/力矩限值、退出恢复和故障演练。当前仅采用官方v1.4位置边界；不是完整硬件保护配置。不可删除私有话题限制后直接连接实机。

## MuJoCo + ROS + C++完整单关节闭环（2026-12-10）

已新增 `scripts/mujoco_ros_loop.py`：物理状态→ROS `/x2_pd_lab/arm/state`→C++控制器提案→独立C++监督器→ROS `/x2_pd_lab/arm/command`→PD力矩→MuJoCo。全程强制本机域219和localhost，未连接实机。与此前假状态进程测试不同，这轮状态来自实际MuJoCo物理积分。

环境加载方式同上，执行：

```bash
source /opt/ros/humble/setup.bash
source /tmp/x2_pd_lab_new_workspace/install/setup.bash
python3 tools/x2_pd_deploy/scripts/mujoco_ros_loop.py \
 --model /实际路径/X2_URDF-v1.4.0/X2-Ultra.xml \
 --binary /tmp/x2_pd_lab_new_workspace/install/x2_pd_lab/lib/x2_pd_lab/pd_lab \
 --output /新的闭环结果目录
```

先完成独立workspace构建；若在其他工作目录运行，脚本使用仓库绝对路径。MuJoCo、rclpy、NumPy和六种本机测试消息必须可导入。

四项完成：40/2、45/2各20秒，控制器SIGKILL、状态发布中断。故障约100/102ms后锁定阻尼输出。正常两组仿真时间20.001秒，墙钟约20秒，没有触发3Nm仿真力矩限幅，命令最大接收年龄约4.95/4.33ms。结果及轨迹：`results/pd_mujoco_ros_20261210_01/report.json`、CSV、对比图与进程日志。

40/2最终位置误差约-0.04401rad，45/2约-0.03933rad；峰值位移（相对稳定起始段）约-0.01834/-0.01879rad，返回残差约0.000342/0.000128rad。这是未标定模型里的比较，不能直接选择实机增益，更不能把模型中较好的返回表现当作复现了实机摩擦。桥接脚本暂固定这两组用例和3Nm仿真限幅，并未将全部配置合并为单一真源。

仍是固定基座、其他关节约束且关闭碰撞的单关节闭环，非整机走跑sim2sim。控制器暂以捕获的仿真反馈作为起始目标；实机此前使用MC目标，因此两者初始化语义不同，实机适配须明确处理重力误差及无扰接管。

阻尼回退不是姿态保持；重力下的手臂可能继续移动。监督器自身死亡、主机掉电、通信完全失效、MC控制权交接和实机退出恢复尚未验证，硬件话题仍禁止。下一阶段先在仿真中完善这些接管/恢复场景和配置一致性，再讨论开放实机接口。

## 实机交接协议模型（未接入硬件）

`scripts/handover_protocol.py` 是无 ROS、无发布、无停启服务调用的离线协议模型。捕获 MC 原目标、速度、前馈及逐关节增益，交接首帧原样续接；不会将反馈角替代目标角，也不会把全部增益立即改成40/2。只接受新鲜快照、明确停机证据、零 MC 发布者及独立停机就绪；重复反馈序号不刷新超时，异常锁定。恢复需确认自研发布者停止、唯一 MC 发布者和新 MC 指令。

运行：`python3 -B tools/x2_pd_deploy/tests/test_handover_protocol.py`。这只验证协议拒绝/接受规则，尚未实现原子交接、阻尼输出或恢复服务。停止 MC 后不能假定手柄仍能切模式。不得将此模型当成已完成的实机接管工具。

## MC 基线续接进程验证（2026-12-10）

C++ 新增 `require_baseline:=true`：仅订阅私有 `/x2_pd_lab/arm/baseline`，接收参考 MC 命令。其他13关节原目标和增益不变，左肘目标从命令角初始化，增益在3秒内由原值渐变到选定40/2或45/2，之后按原轨迹执行。反馈异常位移相对初始反馈计算，避免把原有静态跟踪误差误判成接管后位移。默认 false 保留原仿真测试行为。此基线是仿真输入，不是已经实现的原子硬件交接；两个进程必须由同一协调器提供一致快照，当前尚无实机协调器。

`tests/test_baseline_process.py` 在 localhost 域220实际启动两个 C++ 进程，以不同于目标的反馈角验证初始化语义，确认其他13关节保持原指令、左肘50/1渐变到45/2。报告 `results/pd_baseline_process_20261210_01/report.json`。旧进程故障测试重新通过，报告 `results/pd_process_checks_20261210_baseline_regression/report.json`。实机映射仍拒绝。

机上只读核实：10.0.1.41 无 mc 应用；10.0.1.40 上 mc_main PID3397，配置 `/agibot/software/mc_param/robot/lx2501_3_t3d5/mc.yaml`，由 `/agibot/software/mc/bin/em_run.sh` 启动。`aima em get-app mc` 返回应用配置；帮助确认官方 start-app/stop-app 接口。未执行停启。当前 MC 同时负责整机，不能把停止 MC 当作仅停止手臂，不能认为手柄在 MC 停止后仍可接管。
