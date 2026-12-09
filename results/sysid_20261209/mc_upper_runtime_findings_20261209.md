# URS 接收与接管规则核实

日期：2026-12-09。只读检查：从10.0.1.41经SSH读取10.0.1.40的实际配置与ELF反汇编，没有在运控板写入文件、加载模块、附加运行进程、部署程序或发出控制命令。

## 可复核证据

运行库 `/agibot/software/mc/lib/libmc_module_main_subscriber.so.0.0.0`：SHA256 `577aa6c7ca418de6280bc2995690f971b349121cba145d4f16ef015e6b888767`。

- `UpperBodyCommandSubscriber::BuildInternal`，0x1ab3bc～0x1ab3cc：手部模式减1后按uint8比较2，超出范围跳转错误分支。因此URS仅接受1/2/3，0不会被视为忽略手部。
- 0x1ab6dc～0x1ab6f8指向字符串 `invalid hand_sub_mode`，随后走失败返回。
- 0x1ab3f8～0x1ab408：模式1检查hand_pos字节数0x10，即2个double；然后设置双侧手有效掩码。
- HEAD_ONLY存在单独分支，不能把其示例中的0模式照搬给URS。

运行库 `/agibot/software/mc/lib/libmc_runner_upper_body_external.so.0.0.0`：SHA256 `5e8f6e0b812df3ddba89689b6c20443bec8a7ed036e46503886e47073a89d10f`。

- `Run`，0x32004先调用WriteArmsFromCommand，0x32010再调用WriteHandsFromCommand。
- `WriteHandsFromCommand`，0x3162c读取运行配置中左右手状态，0x319d4判断左侧，0x319d8判断右侧。模式1下两侧NONE=0均跳过新增夹爪目标分支，保留既有手部数据。当前状态数组为空，启动配置也明确左右手NONE。
- `WriteArmsFromCommand`，0x31100按关节名称查询配置，0x3115c～0x3116c把配置中kp/kd写到输出命令；不能声称上肢接管保持原PD。

配置 `/agibot/software/mc_param/robot/lx2501_3_t3d5/classic/upper_body_external.yaml`：SHA256 `f58022e55febb54fdbb6953100811bcfcc756e87918951e1d86b5d97a4cfec4b`。14个手臂关节全部kp40、kd2。

启动日志 `/agibot/nfs/soc0/log/log_20261209_173100/mc/mc.log_1_20261209_174615`：39～41行runtime左右手NONE；315～319行URS含rl_cpgtelecon与upper_body_external两个任务。当前日志显示18:08:02成功进入URS并启动upper_body_external。

## 已准备的下一项测试

新增 `tools/sysid/scripts/check_mc_baseline.py`，默认只读；5项本机虚拟ROS测试通过。实机测试由操作员显式添加--send-baseline启动：3秒、50Hz、全部手臂目标不变，仅检验官方MC接收与增益接管。无左肘轨迹、无HAL控制发布、无自动切模式。脚本要求双手NONE且数组为空；任何手部识别变化即停止发送，不能推广到连接灵巧手/夹爪的机器人。

增益改变可能带来真实姿态变化。基准接管先验收，再考虑左肘±0.01rad；脚本结束不恢复MC增益，也不能用停止进程代替手柄接管。

此处结论来自本机特定哈希固件的静态实现检查，非对其他版本的通用保证。实际接收效果仍需由现场基准测试确认。
