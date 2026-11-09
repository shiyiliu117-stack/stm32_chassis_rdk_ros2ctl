# STM32 RDK / ROS 2 底盘固件

面向 STM32H723，与 [ROS 2 Humble 工程](https://github.com/shiyiliu117-stack/Duct_Robot_V2_Ros2Control_humble) 配合。
RDK 负责 ROS 2 控制与任务，STM32 负责执行器驱动、反馈和人工接管。

## 1. 当前进度

- **基础模块**：两轮/四轮底盘、TB6612 探头电机、SBUS、A5 参数、B5 控制及反馈。
- **统一入口**：`VehicleConfig` 负责装配校验，`Robot` 负责调用、控制权、状态与超时。
- **附件**：扫查电机（设备协议 DMTP）和升降/推杆（MD2202）共用 RS485 事务引擎；两路舵机独立使用 TIM1。
- **暂缓**：按本轮要求不实现虚拟轴，协议保留但返回“不支持”。
- **IMU（中断取帧/队列已实现，未自动启用）**：解析器提供软件初始化和8类报文解析；BSP提供FDCAN2配置/启停、中断取帧、64帧原始队列与接收统计。BSP已编入固件以连接ISR/唯一HAL回调，但main不初始化、不消费；接收通知/NVIC仍关闭，解析器暂不链接，无方向闭环或ROS上传。

上电配置仍为两轮履带加TB6612。
两种默认车型模板本身不变，附件组合仍由启动配置独立选择。
本轮为源码接入与无硬件验证，未烧录、未完成实车验收。运行状态及限制见下文。

## 2. 车型与接线

底盘构型与附件独立配置。下表是已确认的默认装配，不是车型的模块白名单；
两轮可以增加扫查/升降电机，四轮也可以增加探头电机，无需新增车型。

所有模块的逐信号接线、机械参数、CAN/RS485寄存器、A5/B5帧格式、控制权和配置入口，
见 [底盘全部模块资料（Markdown）](docs/vehicle_modules.md)。

| 整车配置 | 底盘电机 | 附件 |
|---|---|---|
| `RDK_TRACKED` | Motor2 左、Motor4 右，DM-S3519 | 两路 TB6612 探头电机；舵机预留但禁用 |
| `DUCT_FOUR_WHEEL` | Motor1 左前、2 左后、3 右前、4 右后，DM-S2325 | MD2202 升降/推杆、扫查电机；默认不启用 TB6612/舵机；虚拟轴暂缓 |

| 模块 | 硬件资源 | 当前状态 |
|---|---|---|
| RDK 主通信 | USART1：PA9 TX / PA10 RX，921600 8N1 | 已接入 |
| SBUS | UART5：PD2 RX，PC12 TX 已配置，100000 | 已接入 |
| 达妙电机 | FDCAN1：PD0 RX / PD1 TX；经典 CAN 1 Mbps；TIM3 发送节拍 | 已接入 |
| 探头电机1 | PA2/TIM2_CH3；PC11 IN1、PC10 IN2 | 已接入 |
| 探头电机2 | PA0/TIM2_CH1；PE1 IN1、PE0 IN2 | 已接入 |
| 执行轴总线 | USART3：PD8 TX / PD9 RX、PB14 DE，115200 8N1 | 中断收发；扫查地址1，MD2202 地址2 |
| 舵机1/2 | PE13/TIM1_CH3、PE9/TIM1_CH1，50 Hz | 按需启用；与 TIM2 探头电机不冲突 |
| 虚拟轴 | 原 TIM1/PE13/PE9 | 暂不实现，不可启用 |
| 电源 | PC13、PC14 主电源，PC15 5V | 当前同步开关，不是通用停车接口 |

USART1 主链路与执行轴 RS485 分开。DMTP/MD2202 共享总线时，必须串行调度完整请求/应答事务。

## 3. 参数在哪里改

| 需求 | 位置 |
|---|---|
| 上电底盘、启用模块、必需模块、地址、轴行程与限位确认 | `User/config/robot_boot_config.h` |
| 主机/执行轴串口、两种底盘机械基线 | `User/config/board_parameters.h` |
| 当前几何、方向、指令限速、减速比 | `User/drivers/chassis/chassis_motor.h`；控制实现见 `.c` |
| CAN 反馈编码量程、欠压诊断阈值 | `User/drivers/chassis/dm_motor_ctrl.h` |
| 默认模板与资源校验 | `User/config/vehicle_config.c` |
| 统一控制接口、单位与安全约束 | `User/app/robot.h`、`User/app/robot.c` |
| UART、定时器、引脚 | `Core/Src/usart.c`、`tim.c`、`gpio.c`，以及 `Core/Inc/main.h` |

**不要混淆两种编号**：A5 `0x0B` 的 `0=四轮、1=履带`；内部 `VehicleProfile` 不是这个编号。
当前 A5 只切底盘，不会切换附件组合；构型修改经过 Robot 门禁，活动时拒绝。
旧 A5 ACK 没有错误字段，主机必须比对返回的实际参数值，不能仅收到 ACK 就当作设置成功。

新配置的用法：复制 `VehicleConfig_Get()` 默认模板，在可写副本上调用
`VehicleConfig_SetModules()` 设置附件及必需模块，配好地址后确认装配。
模块变化会重新标记为待确认；校验失败不修改原配置。`VehicleConfig_HasModule()` 只查询启用状态。
这些接口仅用于启动前配置，不是热插拔；还须满足驱动支持、依赖、资源与设备就绪检查。

| 底盘 | 轮半径 | 左右轮距 | 驱动器/实际减速比 |
|---|---:|---:|---|
| 履带 | 20 mm | 215 mm | `(3591/187) / 50` |
| 四轮 | 39 mm | 301.4 mm | `25 / 25` |

上位机轮速为真实轮轴 `rad/s`，反馈位置为 `rad`。履带指令乘 `50/(3591/187)`、反馈乘倒数，
由 STM32 完成，ROS 不再重复补偿。`PMAX=12.5、VMAX=200、TMAX=10` 是 CAN 编码量程，不是机械安全限速。

## 4. 通信与遥控

唯一串口进程负责控制和诊断，默认主机链路 **921600 / 8N1**，不要再开独立监视节点抢串口。

| 协议 | 用途 |
|---|---|
| A5 `0x01/0x05` 参数 | 手动线速度 mm/s、角速度 mrad/s |
| A5 `0x0B/0x0C/0x0D/0x1D` 参数 | 底盘构型、轮半径/轮距整数 mm、履带转向比千分比 |
| B5 `0x30/0x33` | 两轮/四轮速度命令 |
| B5 `0x38/0x39` | 两路探头 duty 命令/状态，范围 -1000～1000；不是位置/速度测量 |
| B5 `0x31/0x32/0x34～0x37` | 底盘状态、欠压、转矩、寄存器、温度 |
| B5 `0x3A/0x3B/0x7F` | 时钟同步请求/应答、命令 ACK |
| B5 `0x3C` | 底盘控制权、CH11电平及成功交还计数快照 |

帧长、CRC、端序和字段约定详见 [ros2_protocol.h](User/communication/ros2/ros2_protocol.h)，组包实现见 `ros2control_bridge.c`。
ACK“已接受”不等于机械到位。附件沿用 Humble 的 `0x40～0x56` 编号；
虚拟轴和未具备真实硬件语义的能力明确返回 UNSUPPORTED。扩展接口见模块清单中的协议表。

命令新鲜度使用完整帧接收时的 `HAL_GetTick()`，出队后重新读取同源毫秒时间，
超过500ms的普通命令仍返回 `REJECTED/detail=7`；合法停止不受此门禁阻挡。
不使用任务入口的旧时间，也不从DWT微秒时间换算Robot命令/租约时间，避免混合时基误判。
`0x3A/0x3B` 双向校时仍使用原DWT微秒时间；串口帧长、CRC和ROS接口均未改变。

| 遥控通道 | 功能 |
|---|---|
| CH1 / CH2 | 转向 / 前后直行 |
| CH3 / CH4 | 探头1 / 探头2正反转，中位停 |
| CH5 | 高位持续前进、低位持续后退，中位退出；回中不自动交还控制权 |
| CH7 | 高位使能底盘、低位停车失能，中位保持 |
| CH8 | CH2/CH5 共用速度挡：轮轴 1/2/3 rad/s |
| CH11 | 持续回中至少0.5秒且至少5个有效帧后，低→高申请交还；高位本身不禁止再次人工接管 |

底盘与探头分域仲裁，ROS 对应域命令超过 300 ms 未刷新则停车并释放。
附件控制权租约为 500 ms，长动作需应用显式续租（建议 100 ms）；
持续速度另外需要不超过 500 ms 的新运动意图，单独发心跳不能维持过期速度。
上位机还需检查“用户命令是否过期”，不能靠反复发送缓存命令掩盖操作源失联。

## 5. 目录职责

完整目录树、User/Core逐文件说明、辅助文件与备份用途，以及实际调用关系，
见 [模块资料第18节：工程结构](docs/vehicle_modules.md#18-工程结构文件和文件夹说明)。

| 路径 | 内容 |
|---|---|
| `Core/` | 启动、HAL 外设初始化、中断 |
| `User/app/` | Robot统一入口、调度、运行时和I/O转发 |
| `User/config/` | 板级参数、启动装配、车型模板及资源校验 |
| `User/control/` | 分域控制权、租约、安全状态与保护 |
| `User/communication/ros2/`、`remote/` | RDK A5/B5通信、协议桥与SBUS遥控 |
| `User/drivers/` | 按chassis/probe/scan/lift/servo/imu划分的设备模块；IMU纯解析、未接入 |
| `User/bsp/` | FDCAN、RS485、延时与定时器计算；IMU中断队列已编译但未自动启用 |
| `User/CMakeLists.txt` | 显式列出业务源文件；IMU解析器暂不参与固件链接 |
| `archive/User/` | 原有3份历史备份，保留内容但不参与构建 |
| `tests/` | 目录/引用检查及配置、控制权、协议、驱动和Robot无硬件测试 |
| `Drivers/`、`cmake/` | 原厂 HAL/CMSIS（原许可证保留）、构建工具链 |
| `tools/legacy/duct_web_client.html` | 早期外部 Bridge 网页调试工具，不是当前 RDK 网页入口 |
| `docs/vendor_links.txt` | 原厂资料链接索引，不作为装配参数依据 |

目录规则：头文件和实现放在同一模块，不再额外拆Inc/Src；引用统一从User根开始，
例如 `#include "drivers/imu/imu_can.h"`。只配置一个User搜索根，不递归搜集目录或源码。
新增设备放到 `User/drivers/<模块>/`，实现完成并确认接入后，再显式加入
`User/CMakeLists.txt`；不要把接口草案或历史备份自动编入固件。
目录分层保留协议、参数、控制权和运行行为；IMU底层中断/队列已连接但未自动启用；下一步接主循环出队和解析，再显式开放通知/NVIC。

## 6. 编译与测试

需要 CMake、GNU Arm 工具链（`arm-none-eabi-gcc`）和 Make。在工程根目录执行：

```bash
cmake -S . -B build/LinuxDebug -G "Unix Makefiles" \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build/LinuxDebug -j4
```

产物：`build/LinuxDebug/stm32_chassis_ctrl_ros2control.elf`。
`bash flash.sh` 会编译、通过 ST-Link/OpenOCD **烧录并复位运行**；只在已做好实车安全措施时手动执行。

本轮以CMake及现有Core源码为构建依据。TIM1由舵机驱动按需初始化，`.ioc`尚不是完整的
再生成配置；不要直接用CubeMX覆盖Core。若需再生成，先同步条件初始化、USART3中断和
PE13/PE9资源分配，并保留TIM1自定义入口，避免生成代码提前占用TIM1导致资源冲突。

主机测试（不接硬件；不要加 `-DNDEBUG`）：

```bash
bash tests/run_host_tests.sh
# 可选：带内存/未定义行为检查
SANITIZE=1 bash tests/run_host_tests.sh
```

命令新鲜度与微秒校时分开：完整 B5 帧收到时记录 `HAL_GetTick()`，出队后重新取
同源毫秒时间进行 500 ms 超时检查；该接收时刻也用于 Robot 门禁和运动租约。
`0x3A/0x3B` 校时及反馈时间戳继续使用 DWT 微秒时间，不改变串口帧格式。
测试同时覆盖协议超时边界、回绕、停止优先，以及实际桥接收包/分发路径的时基接线，
避免协议辅助函数测试通过但固件仍调用旧逻辑。超时保护和遥控优先权不因此放宽。

探头驱动保持原有方向和千分比单位：相同非零命令保持输出，同向调速只写 PWM，
启动/换向才先撤销输出再设置方向。停止和非法方向仍强制清零，不依赖缓存是否为零。
相同命令的优化只作用于硬件写入，Robot 控制权和运动租约继续按每条新命令处理。
`test_probe_lift_motor.c` 编译真实驱动及真实引脚定义，覆盖两电机双向重复命令、
同向调速、换向顺序、通道隔离、停车、限幅和初始化失败；不代替实机波形及负载验收。

只生成能力查询帧（不连接硬件）：`python3 tools/inspect_robot.py`。
台架只读查询可显式加 `--port /dev/ttyUSB0`，需要 pyserial，且必须先停止 ROS 串口进程。
查询不会自动使能、运动、回零或续期控制权。

## 7. 安全边界与下一步

- 停车不等于切断吸附/公共电源；上墙调试必须有机械防坠措施。
- 当前欠压诊断已开启，阈值为 **20V**。上报的是保护阈值和观察到的欠压锁存，非实时母线电压；锁存为零不能证明供电一直正常。
- MD2202 手册的位置最大速度单位前后矛盾，暂保留 raw；位置模式停止必须写 `1`，回零不是清计数。详细寄存器和接入约束见 `robot.h`。
- TIM2 探头电机与 TIM1 舵机可以共存；虚拟轴本轮不实现。
- 初始化不自动回零，不自动输出舵机默认角度；运动需显式指令，位置动作还须核对行程与参考点。
- `robot_boot_config.h` 的各轴 `TRAVEL_CONFIRMED` 默认0。原代码的测试脉冲数不是已验证的机械最大行程；填好实测 `MIN/MAX_PULSE` 后才设1。升降/推杆回零还须确认 `HOME_LIMIT_VERIFIED`，本次启动显式回零成功后才允许定位。
- Humble通信库及独立驱动节点已接入附件命令、ACK/操作关联、轴/舵机遥测话题；
  底盘与可选TB6612由ros2_control适配，激活前核验车型和模块能力。
  新增位置轴仍使用pulse等设备单位，尚未增加机械标定后的joint模型或完整扫查任务控制器。
- 下一步是台架逐模块联调和 ROS 端执行流程验收；编译通过不能代替接线、限位、停止响应及实际反馈验证。

文档保留两份：本 README 用于快速使用，`docs/vehicle_modules.md` 用于模块与硬件资源查询；实现细节见源码注释。厂商资料与许可证保持原样。
## 8. CH11 交还与上位机两步人工确认

回中只停车并保留遥控占用，不再以回中本身判定可以恢复自动控制。

1. 操作 CH1/CH2/CH5 接管底盘时，ROS 暂停循迹，网页提示接管并锁定运动/调参。
   CH3/CH4 只接管探头域；CH7/CH8 不触发运动接管。CH11 保持高位也不能屏蔽再次人工接管。
2. CH1～CH5 连续回中至少 500ms 且至少 5 个新有效 SBUS 帧后，人工将 CH11 从低拨到高。
3. STM32 检查遥控在线、无重接管锁、无故障、底盘反馈新鲜且实际停稳、停止事务已完成。
   检查失败会消费该次拨动，必须重新低→高；不能保持高位等待条件恢复后自行交还。
4. 成功交还后仍保持停止。上位机人工点击“启动循迹”并通过视觉/驱动检查后才开始运行。
   关闭接管提示不属于启动确认。

失联仍立即停车并锁住接管；链路恢复后仅保留失联前的遥控占用，不恢复旧运动命令，
仍需新的 CH11 交还确认。故障检查不会清除电机故障或绕过急停锁。

交还配置在 `User/communication/remote/sbus_remote.c`：

```c
#define SBUS_RETURN_NEUTRAL_FRAMES 5U
#define SBUS_RETURN_NEUTRAL_HOLD_MS 500U
```

上述两个条件同时满足才具备交还资格；`SBUS_REARM_NEUTRAL_FRAMES` 是独立的失联回中解锁条件。

固件每50ms发送0x3C控制权快照，不修改0x31/0x32布局。完整帧16字节：
`B5 5B 3C seq tick:u32 return_count:u32 owner:u8 version_flags:u8 CRC16`，整数小端。
`version_flags`高4位为1，低位bit0=遥控在线、bit1=CH11高、bit2=失联后回中锁。
`return_count`仅在遥控实际拥有底盘且本次交还检查全部通过时递增；失联释放、普通回中及探头单独交还不计数。

配套 ROS 发布 `/duct_robot/driver/control_authority` 并录制到MCAP。
旧参数 `auto_resume_after_remote` 保留为 `false`；新代码已停用旧自动续跑逻辑，写 `true` 也不自动启动。
应同时更新本固件、ROS 和独立网页工程；仅更新其中一端不能改变另一端旧逻辑。

## 9. 仓库组织与构建入口

本仓库直接以固件工程为根，不额外套同名目录：`Core/`、`Drivers/`、`User/`、
`cmake/`、`docs/`、`tests/`、`tools/`、`archive/` 与根目录构建文件组成可克隆构建的源码树。
`archive/User/` 的三份历史参考由目录隔离测试显式检查，不参与固件编译。
`build/`、`out/`、`data/`、本地凭据及编辑器缓存不入库；后续修改通过 Git 提交保存。

当前源目录没有 Keil `.uvprojx`，不提供虚构的 Keil 入口。主构建入口为 CMake + GNU Arm；
`.ioc` 用于查看板级配置，重新生成前须遵守第6节的自定义代码保留说明。
`flash.sh` 会真实烧录并复位运行，仓库检查只构建和执行无硬件测试，不调用该脚本。
