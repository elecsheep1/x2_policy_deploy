# LocoMuJoCo Real：X2 真机部署独立审查

日期：2026-12-10。结论：**适配后采用其真机通信与操作底座；不原样运行，不整体替换当前训练/策略栈。**

## 来源与本轮边界

- 官方主仓库 `robfiras/loco-mujoco` 的 Real Robot Deployment 链接指向 `https://github.com/robfiras/loco-mujoco-real`。
- 固定审查提交：`dc9c4d0419d2202c254b4323257759027326197b`，提交时间2026-11-18，main，项目版本0.1.0。
- 本机参考副本：`reference/loco-mujoco-real-audit-20261210`。工作树保持干净，未修改上游源码。
- 审查覆盖根说明、X2 README/ROBOT_GUIDE、X2全部部署脚本、SoC1脚本及容器文件、共享 bundle/观测/动作代码、导出/验证逻辑、相关模型与训练配置、CI及测试。G1专用实机后端不作为本次适用性结论依据。
- 本轮没有连接机器人、安装软件、停止MC、迁移系统状态或发送实机命令。只新建本机参考副本、审查脚本、合成测试包和报告。
- 代码许可证MIT；X2模型目录保留Mulan PSL v2。后续复用须保留对应许可与来源，不能把模型一并标成MIT。

## 一、它如何接管及退出

实际调用链：

```text
加载 bundle / 运动学模型 / 操作端
  → 读取首批关节状态和胯部IMU并做检查
  → SystemMode.enter("Develop_MC")
  → 轮询 GetSystemState，直到 Develop_MC + IN_READY
  → wait_for_command_topics：等待四组命令发布者为0
  → 创建 CommandWriter 的四组 HAL 发布者
  → PD斜坡到首帧并保持
  → 操作员启动策略，先跟踪静态首帧，再开始动作
  → 正常退出/捕获异常时发送一段阻尼指令
  → 退出进程；系统默认留在 Develop_MC
```

- `deployment/x2/deploy_x2.py:564` 的 main 明确执行上述开发模式路线，不是调用 shell 强停MC，也不是走MC输入源优先级仲裁。
- `deployment/x2/lmj_aimdk.py:340` 的 SystemMode 使用完整SDK的 GetSystemState/MigrateSystemState。状态查询可重试；迁移请求只发一次，回复丢失后轮询，避免重复迁移。
- 查询地址为 `/aimdk_5Fmsgs/srv/GetSystemState`，迁移地址为 `/aimdk_5Fmsgs/srv/MigrateSystemState`。作者报告迁移约36秒，不是我们这台机器实测值。
- 四组发布者清空发生在创建自研发布者之前。没有发现运行期间持续仲裁、自动释放或独立抢占保护。
- 普通 deploy_x2.py 结束不会自动恢复原生MC，文档要求迁移Ready或重启。
- x2_joint_test.py 有 `--restore`，其迁移等待接受Ready或Business；不能因此声称普通部署器也自动恢复。SystemMode.enter("Ready")本身只等Ready，不接受随后快速进入的Business，不能不加适配就当通用恢复工具。
- 自定义控制器只运行在PC2/SoC1或外部开发机；指南明确不在PC1/.40运行自研代码。

本机用户提供的 `aimdk-sdk-v1_1_0-aimdk-aarch64-faf4c945-artifacts.zip` 已只读核对：GetSystemState的cur_state/curr_status、MigrateSystemState的state、嵌套请求头、CommonState.SUCCESS=1、SystemStatus.IN_READY=1/IN_MOVE=2与此代码一致。**这证明SDK文件层面的字段匹配，不证明机上安装包、服务地址及固件行为已经验证。**

## 二、模型适配证据

- 上游针对名称为X2 Ultra -N的焕新模型，模型注释明确来源为官方v1.4 X2-Ultra。我们这台铭牌不带N，客服确认焕新版；仍不能仅凭产品名判定所有参数一致。
- 本机加载了上游模型和已有官方v1.4模型。上游有29个策略执行器，头部两关节焊死在训练模型中；CommandWriter另发头部命令，输出共31个关节。
- 29个身体关节名称全部匹配；限位差为0；编译后逐关节轴、关节位置、承载body的局部位置/四元数差均为0。两份模型总质量均为44.801kg。
- 上游改变了碰撞形状、控制器、头部自由度和起始姿态。因此“运动学对齐”不等于完整物理模型相同，更不等于实机动力学已标定。指南引用其他模拟器43.5kg的数字不应套在我们实际加载的v1.4文件上。
- 作者报告在一台机器人、AimDK v1.1.0上完成过有线和SoC1实机运行；部署源码开头仍留着“仅假硬件测试”的旧注释。应按“作者有实机运行声明，但文档存在更新不一致”处理，本轮未独立复现实机效果。

## 三、值得直接复用的部分

1. **系统开发模式接管。** 异步迁移、回复丢失后查状态、创建命令发布者前等旧发布者退出，替代我们之前围绕手工停MC的猜测。
2. **数据读取。** KEEP_LAST(1)、BEST_EFFORT/VOLATILE；Latest在策略周期直接take_message，避免Python executor反复反序列化500Hz状态。它是可比较方案，不能据此宣布我们原先的C++/DDS接收停顿已解决。
3. **按名称映射。** 区分joint_names与actuator_joint_names，分别描述观测和动作/增益顺序；不按数组位置猜测。
4. **SoC1闭环、Wi-Fi只作操作。** 控制器脱离SSH会话运行；键盘/手柄走操作端和FIFO，心跳10Hz，0.5秒失联转站姿目标、恢复后等1秒才重新收按键。
5. **直接USB手柄。** Gamepad读取Linux js设备，毋须joy_node。现有代码固定F710 XInput按钮/扳机编号，我们的手柄必须单独验证映射；不能直接沿用PS5示例映射。机上无/joy不再是该路线的必需阻塞。
6. **拆分验证。** 导出逐项对照→plain MuJoCo→同一控制器与独立ROS bridge→实机。可视化独立子进程、OpenBLAS线程上限和性能日志值得沿用；PC用4线程、SoC1用1线程及实时优先级是作者测得的配置，不应无验证照搬。

## 四、不能直接套我们的策略

| 项目 | LocoMuJoCo Real | 本仓库当前协议/需求 |
|---|---|---|
| 模型文件 | LocoMuJoCo PPOJax/SuperMimic checkpoint导出policy.json/npz | RSL-RL/ONNX；当前model200_contract_v1/v2/v3均为471输入、29输出 |
| 观测 | 配置化tracking goal；PPO参考布局283；SuperMimic encoder/decoder+历史 | 五项物理观测各5帧，term-major旧→新，加6维三模式goal |
| 归一化 | numpy actor自行按mean/var归一化 | ONNX协议要求输入原始观测，模型内归一化；不能再做一次 |
| 动作 | 从模型导出逐执行器scale/offset；目标可能无边界 | 保留我们的默认角、scale、硬限位、目标限速和previous action口径 |
| 行为 | 站姿起止的动作跟踪 | Recovery/Standing/BalanceRecovery，含趴起 |
| 失联站姿 | 策略继续推理，reference改init_state | 必须由我们的模式机定义；不是通用稳定控制器 |

当前三个model200工件只是中间模型/旧协议样本，不代表最新GoalMLPModel已成功导出。当前导出脚本仍导入MLPModel，protocol没有新的归一化版本字段；接入前应以最新checkpoint及其正式导出元数据重新核对，不把旧471维工件当作最终策略。

上游SafetyMonitor约60度倾斜即拒绝/阻尼，与趴起任务冲突；其“站姿安全层”依赖一个仍能正确运行的跟踪策略，不能替代独立监督或原生MC。它也没有补上我们模式切换所需的根高、根线速度和脚接触估计。

## 五、原样上机前必须修正的问题

### 已用原函数本机复现

- **迁移后未重新取样。** wait_for_state仅在complete为false时poll。首次采集后complete保持true，迁移后的第二次调用poll次数为0。ramp_and_hold又先缓存start，再调用_fault刷新状态。用旧q=1.0、新q=0.5、goal=0、dt=20ms构造后，首目标0.99，距新反馈0.49rad；配置斜坡速度只对应每步0.01rad。**这是合成复现，不是实机观察。** 应在迁移完成后清除/更新采样代次，取得所有必需源的新鲜样本，再捕获斜坡起点并检查首帧连续性。
- **消息不完整仍可complete。** 去掉left_hip_pitch_joint后，RobotState仍complete=true、error=None，该关节保持零值。必须检查组内名称集合、数量、重复、每个关节有效性，禁止缺项补零或悄悄回退位置顺序。
- **取消息时间替代了源新鲜度。** 重复序号7、零消息时间戳连续输入后，仍被标为刚收到；sequence仅作日志，不参与失效判断。应结合接收时间、序号推进和可比较的源时间戳。跨时钟时间戳需先校验；仿真counter=0应仅在显式仿真配置中例外处理。

### 源码审查确认的缺口/适配项

- 阻尼和异常处理在控制进程内。SIGKILL、默认SIGTERM、主机故障或全通信失效不能靠finally可靠回退；HAL旧命令仍保留。需要独立监督/现场断动力措施，不能把操作端心跳当进程死亡保护。
- 运行时未持续检查竞争HAL发布者。恢复原生功能前须先结束自研输出、销毁发布者，再迁移并验证；不能依赖启动时的一次零计数。
- SoC1 run.sh含 `podman rm -f "$NAME"`。禁止直接在可能活动的控制会话上重跑；改成发现活动控制器即拒绝，并采用受控退出。
- RobotState不监控头部反馈；CommandWriter对头部直接发0位置、20/1。需要根据本机头部当前姿态/限制明确初始化与回退，不能把身体斜坡等同于头也有斜坡。
- 动作有限值检查存在，但PositionActionMapper的ctrl_range可为无穷，未对真实输出统一应用我们的目标硬限位和限速；spec里的effort_limit不是已经下发到硬件的力矩限制。
- x2_joint_test.py默认±0.15rad，非测试关节阻尼，未选中的组不发命令。它不是我们的0.02rad试验的直接替代，也不承担全身保持。首次迁移前检查与异常路径也弱于完整部署器。不要原样运行。
- F710断连不停止操作端心跳；官方注释也说它不是dead-man switch。键盘/USB游戏手柄与独立硬件急停必须区分。

## 六、本轮实际验证

结果目录：`results/locomujoco_real_audit_20261210/`。

- `source_probes.json`：调用原始RobotState/Latest/Controller方法，假传输句柄复现上述边界；另验证丢迁移回复后只发一次迁移请求、CommandWriter覆盖31槽位。服务测试是模拟响应，不是真ROS服务或真机迁移验收。
- 上游 `tests/test_models.py`：5项通过，`model_tests.xml`。四个SoC1 shell脚本只做bash -n；56个Python文件只做语法编译检查。
- `transport_smoke.json`：原版deploy_x2.py与原版sim2sim_bridge.py，实际两个进程、ROS Humble、本机localhost DDS域231。自建零权重actor、100帧静态参考；未使用--robot，没有模式服务调用或真机连接。
- 测试完成50Hz策略阶段、正常阻尼退出；bridge收到500条组消息，5秒物理/5秒墙钟、500Hz状态，最长状态发布间隔6ms；controller计算p50约1.40ms、p99约3.10ms。
- 吊带始终保留，合成零策略不是学得的控制器；期间肩roll接近/轻微越过软限位，不能把“进程退出成功”解读为站立、动作跟踪或硬件安全通过。
- 本机MuJoCo为3.3.7，指南使用3.16.0；不能将此测试说成完全复现作者依赖环境。
- 未安装loco_mujoco/JAX，未取得作者学得的bundle或最新自有checkpoint，未运行全套训练→导出→teacher-forced parity，不声称策略数值兼容或实机效果已验证。

复现命令（先加载本机ROS与六消息测试workspace，不连接机器人）：

```bash
source /opt/ros/humble/setup.bash
source /tmp/x2_pd_lab_build_20261210/install/setup.bash
python3 -B tools/audits/audit_locomujoco_real.py \
 --repo reference/loco-mujoco-real-audit-20261210 --output /新的结果目录
# run_loco_transport_smoke.py默认使用本次固定参考/结果路径；重复跑须另设日志目录，避免覆盖审查证据。
```

## 七、建议给员工的实施任务

1. 固定上游提交，保留原始参考副本；在独立适配副本复用lmj_aimdk的SystemMode、四组映射、Latest、操作端和bridge，不再扩展第三套自制HAL协议。
2. 先修正迁移后新采样、缺项/重复/时序检测、斜坡首帧与头部处理、受控退出和恢复；增加针对失败路径的本机回归。未覆盖的独立进程死亡保护必须明确列为未完成。
3. 保留我们当前ONNX推理、五帧观测、三模式状态机与动作保护；不要强转成上游PPO观测或加载其站姿跟踪策略冒充我们的任务。
4. 先做不加载策略的单关节PD实验入口，显式完整管理其余关节；幅度/增益沿用本项目批准值，不直接复制±0.15rad或示例全身增益。
5. 用同一适配入口对接隔离ROS bridge及假系统模式服务，覆盖迁移成功/拒绝/丢回复/超时、竞争发布者、Ctrl-C、强杀、断流和恢复Business，不只验证正常启动。
6. 再核对机上完整消息服务和当前固件；真实迁移、头部/全身运动及急停路径交由现场用户执行。现有“只有机载手柄”的确认不能被当成上游已实测的独立kill switch。

最终采用范围：**复用成熟部署实现并补边界，不重建训练、不直接替换现有策略、不立即在机器人上跑原版 --robot。**

## 固定版本源码入口

- 接管/状态/四组命令：<https://github.com/robfiras/loco-mujoco-real/blob/dc9c4d0419d2202c254b4323257759027326197b/deployment/x2/lmj_aimdk.py>
- 主控制器：<https://github.com/robfiras/loco-mujoco-real/blob/dc9c4d0419d2202c254b4323257759027326197b/deployment/x2/deploy_x2.py>
- 实机指南：<https://github.com/robfiras/loco-mujoco-real/blob/dc9c4d0419d2202c254b4323257759027326197b/deployment/x2/X2_ROBOT_GUIDE.md>
- SoC1部署：<https://github.com/robfiras/loco-mujoco-real/tree/dc9c4d0419d2202c254b4323257759027326197b/deployment/x2/soc1>
