# Project Agent Instructions

This is the canonical project-specific instruction file. The root `AGENTS.md`
is a small discovery and deployment hook; keep project guidance here.

## Build and Debug

```powershell
.\make.bat                       # Default build (-Os, debug modules on)
.\make.bat clean                 # Clean build artifacts
.\make.bat flash                 # Flash via OpenOCD
.\make.bat rtt                   # RTT servers: shell 9090, waveform 9091
.\make.bat auto                  # Clean, build, flash, and start RTT
.\make.bat rttv                  # Open the RTT log viewer
mingw32-make BUILD=debug          # Unoptimized build (-O0)
mingw32-make BUILD=release        # Production build
mingw32-make TARGET_CHIP=<chip>   # Select a target explicitly
mingw32-make size                 # Display ELF section sizes
```

`Makefile` and `make.bat` are authoritative. Available targets are the
subdirectories under `target/`; the shared default target is `stm32g431`.

For MCU debugging, follow [the AITrace skill](skills/aitrace/SKILL.md) and use
`.\tools\aitrace.exe` as the single AI-facing entry point. Start with passive
RTT shell, waveform, or USB CDC capture. Get explicit confirmation before CPU
halt, reset, or GDB operations. Build and flash only through the commands above.
`tools/dev_debug.ps1` is deprecated; do not recreate or use it by default.

## Repository Boundaries

```text
src/                  Application entry
class/                Business objects
peripheral/<chip>/    MDI hardware adaptation
peripheral/driver/    Chip-agnostic device drivers (e.g. AS5600)
foc/                  Hardware-independent FOC framework
target/<chip>/        Target build and OpenOCD configuration
vendor/               Vendor libraries and submodules
modus/                MODUS framework submodule
tools/                AITrace, RTT viewer, and development utilities
```

Business code accesses hardware through MDI. Do not include vendor headers or
call vendor HAL functions directly from business modules. Keep target-specific
implementations in `peripheral/<chip>/` or `target/<chip>/`.

MDI uses compile-time capability interfaces as the default architecture. Prefer
typed operations such as `MDI_PWM_SetDuty`, `MDI_PWM_SetFrequency`,
`MDI_ADC_Sample`, and `MDI_I2C_Transfer` over a universal `read/write/control`
ABI. `_Generic` is allowed only as compile-time dispatch to a typed direct or
`static inline` implementation. Do not put command switches, `void *` physical
values, or runtime device dispatch in FOC hot paths. Stream and Flash may retain
Read/Write because their semantics are data-oriented. FOC depends on a narrow
real-time hardware capability interface; it does not depend on board `HW`, HAL,
or MDI command identifiers.
Naming such as `ptXxx` is a readable convention, not a mandatory interface
rule; use the name that best describes ownership and semantics.

FOC hardware integration follows one direct target-bound contract
(`foc_SampleCurrent()` / `foc_SetDuty()` via target `foc_port.c`). The full
contract is defined in "L1.8 FOC 硬件边界" of
[the embedded-coding skill](skills/embedded-coding/SKILL.md); do not restate
it here.

## Coding and Change Boundaries

Before writing or reviewing embedded C, read
[the embedded-coding skill](skills/embedded-coding/SKILL.md). Keep its coding
rules and workflow in that skill rather than duplicating them here. The skill
file is the single authority for embedded coding and MODUS usage.

- Preserve unrelated worktree and submodule changes.
- Do not stage, commit, switch branches, or push unless explicitly requested.
- MFOC: do not add `mfoc_scalar_is_finite()` checks by default. Consult the
  user before introducing new uses or equivalent NaN/Inf validation.

## 通用工程协作与代码质量规范

所有任务默认生效，覆盖架构设计、编码实现、测试验证与交付沟通。

### 1. 先查证，再动手

- 涉及既有行为、框架机制、协议、接口、默认值或运行配置时，直接核对目标版本源码，不凭记忆、旧文档或历史分支下结论。
- 先查底层框架、标准库和项目已有入口、状态机与原语，优先复用或最小扩展。
- 仅修改任务相关范围，避免借修复之名大范围重构、格式化无关代码或为减少行数压缩可读逻辑。
- 用同一证据标准评估用户、他人和自己的方案。发现安全隐患、边界冲突或更简方案时，写代码前说明依据、风险与替代选项。

### 2. 架构与状态设计

- 未经明确批准，不新增外部命令、公开 API、配置项、冗余状态标志或临时时效令牌。
- 在源头分离不可恢复故障与可恢复阻断、业务与通信状态、持久配置与瞬态缓存。禁止混判后在调用处叠加反向豁免。
- 等待人工确认、介入或显式恢复的状态不得自动过期或静默取消。超时保护仅用于失联、死锁、执行卡死、硬资源耗尽等真实异常。此条优先于技能中对等待超时的一般要求。
- 保持外部接口、交互流程与用户既有心智一致，内部细分状态不增加手动步骤或碎片化入口。
- 修复时检查同类别、同层级分支，交付时说明同步处理情况或暂缓理由。

### 3. 可读性与复杂度

- 单条 if、return 或循环条件的顶层逻辑项原则上不超过 4 项，超出时按单一职责提取具名谓词，避免跨处重复拼装。
- 优先早返回处理错误、拦截和边界，主路径自上而下。禁用嵌套三元表达式和单行堆叠多条语句。
- 集中、显式表达状态机与准入门禁的允许、拒绝原因和转移路径，避免隐式副作用和多处标志位耦合。
- 注释仅说明原因、归属和关键不变量，如并发读写权、锁顺序、时序前提、跨边界契约和刻意保留的非直觉行为，禁止复述代码。

### 4. 跨边界与契约一致性

- 跨模块、进程、前后端、客户端与服务端、上下位机交换数据时，逐项核对生产与消费两端源码，包括枚举编号、字段名、错误码、单位、时序、中间态与边界值。
- 边界语义变更时同步更新接口文档、消费方解析与回归样本。

### 5. 测试与验证

- 跨边界解析、状态流转和协议处理必须使用生产方真实代码输出或真实抓包、日志驱动，禁止仅凭理想手写数据自证。
- 从真实默认配置与冷启动建立夹具，先跑通相关的 3～5 条高频主操作，再做异常注入与边缘测试。不得预置理想就绪态绕过初始化。
- 覆盖中间态、并发与叠加操作、重复触发、乱序、截断及非零残留字段，不能只测静止归零终态。
- 不用循环次数或微断言数量替代关键路径覆盖。旧构建产物不得作为证据。偶发失败须记录原貌并查明根因，重跑通过也须披露。

### 6. 交付前自检与证据汇报

1. 以未参与开发的维护者视角通读全部 diff，确保核心流程、状态转移和失败退出路径易懂。必要时在变更内做等价局部提取。
2. 核对 git status 与新增文件，清理本轮临时脚本、调试缓存与重复副本，保护他人及无关改动。
3. 分开汇报已验证事实（静态检查、单元测试、真实样本回放、集成联调或真实环境运行，附版本或构建产物）、源码或日志推断（附依据与前提）、未覆盖范围与已知局限。
