# 本机回归测试

使用本机 C 编译器（GCC/Clang/MinGW），不要使用 `arm-none-eabi-gcc`。在仓库根目录运行：

```sh
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Windows 可用 CLion 自带 MinGW；将其 `bin` 目录加入 PATH，并按需传入 CMake/Ninja 的完整路径。

测试编译实际 `firmware/App/cali.c`、`firmware/App/servo.c` 和 FOC 代码，以内存 NV、模拟编码器代替硬件。覆盖正反方向、正负多圈运动、跨零、置零后重启、零点附近移动、读取失败时使用上次有效采样的启动路径，以及单圈恢复的范围限制。测试不验证 ADC 电气采样或实际时钟故障，后两者仍需板上验证。

`current_loop_test` 使用实际 PI、坐标变换及 SVPWM 驱动 RL 模型，覆盖延迟、参数偏差、饱和、母线变化及非法输入。`current_integration_test` 编译实际 Servo/Comm/NV，模拟硬件并验证关桥、恢复、CAN 编码、NV V2/V3→V4 迁移和数字采样窗口。模型结果详见 [电流环整定](../guide/current-loop.md)，不代表实板测试。

`protect_YH_JM`、`protect_YH-JM-6012` 用两种额定电流编译保护模块，验证按板卡推算的指令上限与跳闸阈值、过压确认与回差、回馈收缩比例、欠压只在输出时计数，以及 I²t 降额、跳闸与冷却时间。`current_integration_test` 另经实际 Servo 验证过压关桥和母线未回落时拒绝清错。

`current_zero_test` 验证静止、关桥条件下的电流零点学习：连续稳定时间、噪声方差、启动零点偏移边界及失效重置；模型通过不代表实机整定通过。

`gd32_current_zero` 直接编译实际 GD32 ADC 驱动，以寄存器替身验证上电浮点零偏、硬件禁桥与软件授权双重门控、就绪时序、缺样/贴轨/方差异常时重置和样本只消费一次。它不替代板上 ADC 电气噪声和 ISR 时序验证。

`current_calibration_jm`、`current_calibration_6006`、`current_calibration_6012`、`current_calibration_4310` 使用四种实际板卡配置执行相同的 ATN2 协议、静止/零点就绪等待、暂存齿槽表、斜坡速度、位置验证及完整参数存储测试。原 YH_JM 的双编码器机械运动另由 `vernier` 覆盖。这些测试验证固件流程，不表示四种实物已经整定通过。

上述校准测试和 YH_JM2 的 `pipeline_dyn_jm2` 都用正反向 40 rad/s 和静止输入验证第 6 步的差分测速，覆盖首次填满、环形缓冲区回绕和清空后重新采样。堵转场景检查各板的电流爬升、限幅和无效数据拒收。

各型号配置均用恒加速度和线性变化的 Iq 核对 15 ms 窗口的时间跨度、积分与位移。跌回低速区后必须丢弃未完成的窗口，漏采电流后要再收齐 9 ms 连续数据，首个窗口恰在滑行切换点收齐时应计入。另用两组受限和一组未限幅的 d、q 电感组合，验证试验增益与模拟提交、重启后的增益一致。

第 6 步简化运动模型覆盖正负两种转矩方向。6012 按 0.80 A 起转，6006 按 0.705 A 起转并使用一组历史候选参数，其余型号按 0.35 A 起转。要求每段加速均到达各板滑行切换速度，JM2 完成四次往返，其余三次。联合求解须能推进到第 7 步，估计惯量的相对误差小于 2%。这些模型参数和误差门槛仅用于仿真。

`servo_single_encoder_6006`、`servo_single_encoder_6012` 与 `servo_single_encoder_4310` 使用对应型号配置，覆盖 6:1、7.75:1、10:1 减速器的输出位置、跨圈累计和置零后重启。`current_calibration_6012` 还检查单主编码器能力声明、扫转采样，以及旧双编码器标定记录的加载和清除游标标记后的保存。

`vernier` 用原 YH_JM 的 30/31 齿配置编译实际 Servo/Cali/Comm/NV，检查整段 31 圈内的解码、各圈接缝、零点恢复和关桥补定圈。机械模型含第二编码器固定零偏、齿隙和周期非线性，非线性幅度取自原 YH_JM 样机。6012 已改为单主编码器配置，不再作为双编码器测试目标。

电流协议的 Python 单测还可运行：

```sh
python -B -m unittest discover -s tests -p test_current_protocol.py -v
```

安装 `host/requirements.txt` 后包含 Qt offscreen 检查；未安装 GUI 依赖时相应部分会跳过。
