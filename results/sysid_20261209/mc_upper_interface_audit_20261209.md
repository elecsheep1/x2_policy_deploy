# MC 上肢接口核实（2026-12-09）

核对来源：在线 AimDK 1.1.0 手册、用户提供的官方 SDK zip、机上 SDK 示例及实时 ROS 图。没有发送运动命令、切换模式或修改官方 SDK。

## 已确认

- 当前 MC：JOINT_DEFAULT，status=100。
- /mc/upper_body_command 已有官方 mc_ros2_node3382 订阅，无发布者；类型 UpperBodyCommandArray，BEST_EFFORT + VOLATILE。
- 官方流程：STAND_DEFAULT（SD）→ UPPERBODY_REMOTE_SPLIT（URS）。头部目标在 URS 中无效。
- 上肢消息字段、双臂左7右7顺序与本机 SDK 一致，左肘索引3。建议50Hz，时间戳偏差不得超过200ms。
- 6秒接收1170条手部状态，左右HandType均0、数组为空；GetHandType查询同样返回左右0。
- 6秒未收到手部命令；ROS图仍显示MC为手部command发布者。发布端点存在不代表期间确实发过消息。
- 官方 Python 示例会将14个手臂目标全部设为0，不适合当前左肘小幅测试。
- hand_sub_mode=0仅出现在官方HEAD_ONLY示例中；未找到其在URS中“忽略手部但接受手臂”的明确约定。HAL HandType.NONE=0与此字段不是同一种枚举，不能混用。

## 当前不能证明

手部0表示当前未连接/未识别，不证明物理手部不存在，也不证明无需手部字段的URS指令必然接受。公开SDK提供的是消息及客户端，没有本轮所需的MC服务端处理分支；不能据示例推断手部模式0、空数组、断流后的保持/回退行为。

## 下一步操作员现场测试

先只验证模式切换，不启动上肢命令发布者。双脚正常触地承重，吊架作防跌落保护；不得让吊带把机器人完全提离地面后测试稳定站立。现场人员操作SD，确认状态STAND_DEFAULT且status100并观察稳定后，再操作URS并确认UPPERBODY_REMOTE_SPLIT及status100。若出现拒绝、超时或异常运动，停止后续步骤并保留输出；不要循环切换或跳过保护。

可直接使用机上已有 /home/agi/aimdk/src/py_examples/py_examples/set_mc_action.py，无需编译或修改SDK。模式切换本身可能改变全身姿态，由操作员执行。此阶段不运行官方upper_body_control示例、不测试手部、不发送左肘目标。切换后的目标与反馈需重新采集，不能沿用JD阶段旧基准。

参考：[上肢接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/upper_body_control.html)、[模式切换](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/modeswitch.html)、[手部接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/endeffector.html)。
