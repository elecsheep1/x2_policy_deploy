# X2 实机工作交接（2026-12-09）

## 当前状态与约束

机器人已由客服确认是旗舰焕新版；用户确认末端为基础版固定手形外壳，不是可控灵巧手。SoC1：10.0.1.41，宿主用户run；rootless Podman容器aimdk-dev属于run。容器自研工作区/home/agi/x2_sysid_ws，SDK/home/agi/aimdk。最后一次只读采集观察到STAND_DEFAULT/status100。开始任何新运动前必须重新核对现场状态、双脚承重及吊架保护，不能把本文件当作当前现场状态保证。

用户约束：不修改官方SDK；修改须取得授权。后续用户授权本轮交接、取回所有容器新增改动、提交及推送。禁止保存SSH密码。主动测试由现场用户执行；不可自行启动、增加幅度或改PD。全程保留手柄接管，Ctrl+C不是急停。

## 代码与运行位置

源代码在tools/sysid；容器src/x2_sysid中仍有早期源码，最新独立上肢脚本位于/home/agi/x2_sysid_ws/mc_preview_20261209_01。交接归档须同时保存二者，不能用旧src覆盖本机新版本。

- diagnose_receive.py与joint_probe.cpp：只读接收故障诊断、线程/时间证据、深度100/1对照。
- preview_mc_elbow.py：不创建控制发布者，只读取MC目标生成预览。
- check_mc_baseline.py：默认只读；--send-baseline显式发送不变位置目标，验证MC增益接管。
- trial_mc_elbow_small.py：v2，0.005rad；独立容器v2文件与本机此文件对应。
- v3：0.01rad/7秒，新增MC目标、位置、速度、effort、时间、序号记录。
- v4：0.02rad/10秒。
- v5：弯肘-0.02rad，19秒：原目标3秒/渐变4秒/峰值3秒/返回4秒/原目标5秒。
- trial_mc_elbow_extend_v6.py：与v5相同但伸肘+0.02rad。

以上脚本默认只读，--execute才运动。上肢脚本不发布HAL控制，不切模式，保留反馈年龄、序号、关节错误、限位、发布者冲突、手部NONE及异常位移检查。程序completed只代表流程完成；acceptance_confirmed_by_target_tracking指MC输出目标响应，不代表实物完整跟踪。elbow_position_changed仅表示达到可测位置变化。

## 通信诊断

曾有probe独立接收线程超时100ms，而同机录制器继续收到状态。host GDB通过podman unshare抓栈，定位发现线程卡在FastDDS SharedMemGlobal::open_port_internal/nanosleep，其他UDP读线程受相关锁影响。不能直接认定所有通信问题都由SHM引起，更不能清空/dev/shm。

临时进程级UDP配置/tmp/x2_sysid_udp_only_20261209.xml，SHA256：83c33a8e659d9df4be8803a79a05cbb70cc6428ad46e7c3867177e4dd6206a14。仅测试进程使用FASTRTPS_DEFAULT_PROFILES_FILE，不改官方服务环境。官方/etc/ros_dds_configuration.xml SHA256仍为6bd06d226e4c7a5e72caf9cc44613ab26a469940f286dd887d5a2b1d81af2a0b。

UDP五话题3次短时只读测试通过，但后续仍见状态接收年龄约32ms、MC命令年龄约42ms；不等于实时保证。IMU发现缺失在UDP配置创建前已有记录，不能归咎于UDP；一次重启恢复。官方服务未被停止。

## 实机控制与关键发现

官方接口/mc/upper_body_command，UpperBodyCommandArray，BEST_EFFORT/VOLATILE，推荐50Hz。SD→URS模式流程已实测成功。URS腿部由官方rl_cpgtelecon保持，上肢upper_body_external接管。不能在官方MC活动时另加HAL竞争发布者。

机上实际固件静态核实：URS拒绝hand_sub_mode=0；模式1要求两个手部值，手写入分支对运行配置为NONE的两侧跳过夹爪目标更新。当前手部查询及状态均左右NONE、空数组，启动配置也是NONE。脚本模式1/[0,0]仅适用该具体固件与NONE配置，不能推广到连接手部。

实际库：libmc_runner_upper_body_external.so.0.0.0 SHA256 5e8f6e0b812df3ddba89689b6c20443bec8a7ed036e46503886e47073a89d10f；订阅库SHA256 577aa6c7ca418de6280bc2995690f971b349121cba145d4f16ef015e6b888767。上肢模块把velocity/effort置0，写入配置kp40/kd2。官方配置路径/agibot/software/mc_param/robot/lx2501_3_t3d5/classic/upper_body_external.yaml，未修改。接管前MC增益不同，不能声称高层测试不改变实际PD；只是脚本不直接指定增益。

当前SD命令观察到14关节前馈effort均0；这不证明电机驱动内部无补偿。上肢接口无PD字段；底层JointCommand.stiffness/damping可指定逐关节Kp/Kd。未实施PD调参。切换SD不保证清除上肢目标或恢复原增益。

## 试验结论与纠错

- 0.005与0.01rad目标有变化、effort有变化，实测肘角未变。
- 人工弯肘的首次粘贴只覆盖静止段，曾错误怀疑反馈冻结；完整20秒manual_elbow_20261209_201258记录证明反馈变化，已纠正，不得继续把编码器故障作为已确认结论。
- 人工运动9956条左肘记录：位置-2.19653至-0.32414rad，错误码0；100ms位置变化率与速度相关系数0.99884、比例约1，但低速时速度常固定-0.0122108rad/s，不能只看速度判断小幅运动。
- v4弯肘0.02rad：最大位移0.002685rad；返回残留约-0.001220rad。
- v5首次/重复：起始角只差0.000192rad；峰值平均变化-0.004602/-0.005560rad；末段残留-0.003008/-0.003211rad。首次可测步进5.109/5.161秒（轨迹3秒开始），effort均约-1.275Nm；不是已标定摩擦阈值，也不是纯通信延迟。
- v6伸肘+0.02rad：前进0.019750rad，随后仅返回0.002109rad，最终残留+0.017641rad；不能称双向跟踪良好。与弯肘重复试验初始肘角相同，但全身姿态/负载历史未完全控制。

数据支持方向不对称和起动/返回滞后；摩擦、死区、重力/负载仍是候选解释，未确定根因或电机故障。

## 模型、IMU与重力估算

官方v1.4基础模型左肘下游质量1.727kg；末端wrist_roll质量0.338kg、质心z=-0.086394m。灵巧手版将此连杆改0.081kg并另加手链，因此基础版没有独立手关节不代表漏算固定末端，但实际质量仍未独立验证。

10秒姿态观察gravity_pose_capture_20261209.json：腰pitch11.7045°，胯/胸原始加速度倾角2.496°/16.433°；加速度模长9.818/9.791。此采集按25条抽样保存摘要，不是无损全频录制。

使用URDF、采集关节角及用户此前提供的出厂R矩阵，静态左肘保持力矩不同坐标假设约-1.159至-1.255Nm，外参假设下约-1.20至-1.23Nm，两路重力方向差0.759°。未核实发布IMU是否已旋转，不得把外参重复应用或把估算直接下发。旧腰零位/直立假设-1.80Nm不适用于实测姿态。计算脚本备份见本轮归档/交接补充文件。

## 建议后续工作

1. 核实IMU发布坐标、外参是否已应用，验证静态力矩模型与末端惯性。
2. 若调PD，先明确控制权交接：高层上肢接口无PD字段；HAL需要完整安全接管与独立故障监督，不能直接追加发布者。用户未授权修改官方配置。
3. 需要原始多关节状态与命令同步记录，当前主动脚本主要记录左肘及全臂最大变化量，无法完整识别全身负载变化。
4. 不把平均500Hz、一次completed、或MC目标变化当作闭环可靠性/实机跟踪验收。

## 验证及备份

本机虚拟ROS测试覆盖只读不发布、两种起始增益、MC不接受目标、断流、序号停滞、非预期增益、异常位移、手部变化和轨迹限位。v5/v6各10项通过。所有实机运动均由用户现场执行。

本轮完整容器自研工作区备份包括src、独立脚本、data、build/install/log、x2_sysid_backups与临时UDP配置；这些构建产物只作为快照恢复参考，不能跨架构当作可用二进制。分卷清单与校验值见backups/container_20261209_full。不要把宿主机官方SDK或系统覆盖为此归档内容。

本轮归档SHA256：e93cfcc8a6b9ee8b7ef7868aa28daaba6967e57f923fe2d2d7d185c4b3f1a24e，89,119,407字节；2个分卷，726个条目。7组本机模拟回归共56项通过。容器src与本机README、mock_integration.py、CMakeLists.txt、package.xml不同；以快照保留容器版本，本机版本不覆盖。完整未分卷归档留在本机但Git忽略，远程分卷可完整重组。
