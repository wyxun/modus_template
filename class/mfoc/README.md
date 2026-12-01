# MFOC 在 MODUS 中的接入示例

G431 和 AT32F413 目标使用同一套应用代码。接入 MODUS 项目时，可参考前台服务和波形采集这两个入口。

| 入口 | 职责 |
| --- | --- |
| `mfoc_app.c` | 注册 MODUS 对象，组装 Motor 配置，在前台初始化、运行和处理电机命令。 |
| `mfoc_debug.c` | 提供调试波形和观测量。`mfoc_waveform_config.h` 选择通道，角度波形使用控制帧当拍读取的位置。 |

完整 ADC 帧就绪后，两块板的[共用中断入口](../../peripheral/mfoc/mfoc_motor_irq.c)通过 `peripheral/<chip>/mfoc/mfoc_motor_irq_binding.h` 绑定实际向量和采样应答，执行 Motor 的 `Step`。开启 `MFOC_RUNTIME_BUS` 时，两块板也共用[母线采样交接和开桥联锁](../../peripheral/mfoc/mfoc_board_bus.h)。

电机物理参数见 `src/motors/`，采样频率、反馈选择和 PI 整定见 `target/<chip>/mfoc_config.h`，ADC、PWM 和位置采集见 `peripheral/<chip>/mfoc/`。使用其他框架或裸机时，可直接参照[独立库移植模板](../../mfoc/port/template/)。
