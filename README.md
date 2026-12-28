# STM32 RDK 底盘固件

面向 STM32H723，与 `Duct_Robot_V2_Ros2Control_humble` 配合。
RDK 负责 ROS 2 控制与任务，STM32 负责执行器驱动、反馈和人工接管。

## 1. 当前进度

- **基础模块**：两轮/四轮底盘、TB6612 探头电机、SBUS、A5 参数、B5 控制及反馈。
- **统一入口**：`VehicleConfig` 负责装配校验，`Robot` 负责调用、控制权、状态与超时。
- **附件**：扫查电机 DMTP 与辅助轴 YDMTMCA 分别使用两条 RS485 总线；两路舵机独立使用 TIM1。
- **暂缓**：按本轮要求不实现虚拟轴，协议保留但返回“不支持”。
- **IMU**：DETA40 COM1 接 STM32 UART7。TX1 接 PE7/RX，RX1 接 PE8/TX，共地。UART7 配置为 921600、8N1，使用 DMA 接收。STM32 由 USART1 发送 B5 遥测。
  `ROBOT_BOOT_IMU_ENABLED` 默认为 1，定角旋转使用新鲜 IMU 反馈。CAN3 排查可通过 `CAN3_RAW_DIAG=ON` 构建。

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
| `DUCT_FOUR_WHEEL` | Motor1 左前、2 左后、3 右前、4 右后，DM-S2325 | YDMTMCA M1/M2、扫查电机；默认不启用 TB6612/舵机；虚拟轴暂缓 |

| 模块 | 硬件资源 | 当前状态 |
|---|---|---|
| RDK 主通信 | USART1：PA9 TX / PA10 RX，921600 8N1 | 已接入 |
| SBUS | UART5：PD2 RX，PC12 TX 已配置，100000 | 已接入 |
| 达妙电机 | FDCAN1：PD0 RX / PD1 TX；经典 CAN 1 Mbps；TIM3 发送节拍 | 已接入 |
| 探头电机1 | PA2/TIM2_CH3；PC11 IN1、PC10 IN2 | 已接入 |
| 探头电机2 | PA0/TIM2_CH1；PE1 IN1、PE0 IN2 | 已接入 |
| 扫查总线 | USART3，PD8 TX / PD9 RX / PB14 DE，115200 8N1 | DMTP 地址 1 |
| 辅助轴总线 | USART2，PD5 TX / PD6 RX / PD4 DE，115200 8N1 | YDMTMCA M1 地址 2，M2 地址 3 |
| 舵机1/2 | PE13/TIM1_CH3、PE9/TIM1_CH1，50 Hz | 按需启用；与 TIM2 探头电机不冲突 |
| 虚拟轴 | 原 TIM1/PE13/PE9 | 暂不实现，不可启用 |
| 电源 | PC13、PC14 主电源，PC15 5V | 当前同步开关，不是通用停车接口 |

USART1 主链路与执行轴 RS485 分开。两条 RS485 总线分别调度完整请求和应答。MAG 加装 YDMTMCA 时，在启动模块位图加入 AUX_AXES，并自行标定每轴行程和零端限位。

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
| B5 `0x68/0x69` | IMU逐项数据/接收诊断；只上传，不是控制命令 |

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
| CH11 | 低位允许人工动作抢占；高位停止遥控拥有的域并交还 ROS |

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
| `User/app/` | Robot统一入口、IMU主循环服务、调度和I/O转发 |
| `User/config/` | 板级参数、启动装配、车型模板及资源校验 |
| `User/control/` | 分域控制权、租约、安全状态与保护 |
| `User/communication/ros2/`、`remote/` | RDK A5/B5通信、协议桥与SBUS遥控 |
| `User/drivers/` | 按chassis/probe/scan/lift/servo/imu划分的设备模块；IMU解析器已由主循环服务调用 |
| `User/bsp/` | FDCAN、RS485、延时与定时器计算；IMU配置、接收启停、中断原始队列和诊断 |
| `User/CMakeLists.txt` | 显式列出22个业务源文件，含IMU接收、解析、服务、遥测及定角计算 |
| `archive/User/` | 原有3份历史备份，保留内容但不参与构建 |
| `tests/` | 目录/引用检查及配置、控制权、协议、驱动和Robot无硬件测试 |
| `Drivers/`、`cmake/` | 原厂 HAL/CMSIS、构建工具链 |

目录规则：头文件和实现放在同一模块，不再额外拆Inc/Src；引用统一从User根开始，
例如 `#include "drivers/imu/imu_can.h"`。只配置一个User搜索根，不递归搜集目录或源码。
新增设备放到 `User/drivers/<模块>/`，实现完成并确认接入后，再显式加入
`User/CMakeLists.txt`；不要把接口草案或历史备份自动编入固件。
IMU主循环出队/解析已接通。主循环内通过 `ImuService_GetFeedback()` 复制反馈，使用前以
`ImuService_IsFresh(mask, HAL_GetTick(), max_age_ms)` 检查所需项，并查询
`ImuService_GetDiagnostics()` 区分接收故障与解析错误。复制成功不表示设备健康。
启动开关在 `User/config/robot_boot_config.h`，设0可保留软件服务并关闭CAN3硬件启动。
设1时先初始化软件，再显式Start并开放接收通知/IT0；未接IMU不阻塞、不伪造姿态。
ROS链路已接入：`imu_telemetry.c`编码 → USART1 → 独立driver原始遥测 → hardware只读sensor
→ `imu_broadcaster` → `/imu/data`。每项最多50Hz发送新数据，状态10Hz；未接IMU只发无样本状态。
IMU定角入口 `Robot_RotateRelativeDeg(context, angle_deg, max_omega_rad_s)` 已实现。
角度[-180,180]度且非0，速度上限0.05～0.5rad/s；ACCEPTED后通过Robot操作记录异步查询。
协议6A请求、6B停止，ROS控制器持续显式底盘心跳；普通零轮速不覆盖动作或续旋转心跳。
四元数局部增量+陀螺仪PD、限速/限加速度、到位停稳与故障退出见模块资料第19节。
安装法向/执行符号/增益在 `User/config/imu_rotation_config.h`，须按实际输出坐标核对。
未接IMU拒绝旋转，不回退编码器或定时猜角；普通底盘与其他模块不依赖该闭环。
字段表和时间/有效性约定见模块资料第19节。下一步连接真实IMU台架验证；当前未烧录，尚无实帧验收。

## 6. 编译与测试

四驱现场构建传入 `-DROBOT_BUILD_DUCT=ON`，选择四轮底盘、扫描轴和 YDMTMCA；普通构建仍选择两驱。
实机启用定位和回零前，在 `User/config/robot_boot_config.h` 分别填写三个轴验证过的行程，确认 M1/M2 零端限位。

M1/M2 可分别配置 10–3200 pulse/s。配置经 YDMTMCA 读回确认后保存到 Flash 最后一个扇区，普通重启保留，
整片擦除会清空。保存失败时恢复原先的速度，恢复完成前禁止该轴接受运动。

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
- YDMTMCA 定位速度沿用旧上位机的电机角速度 rad/s，受每轴 1000 pulse/s 默认上限约束。停止过程写 101 寄存器的 0 和 4096。上电自动回零时暂用 3000 pulse/s，完成后恢复各轴原速度并核对读回，独立回零使用各自保存速度。
- TIM2 探头电机与 TIM1 舵机可以共存；虚拟轴本轮不实现。
- 初始化不输出舵机默认角度。仅四驱 DuctFourWheel 在下列标定全部完成后上电自动回零一次，与网页是否打开、ROS 运动开关无关。首次标定后上电前须清空机构运动范围并确保急停可用。
- 等待四轮静止及模块反馈最多 10 秒。M1、M2 同一轮提交回零（USART2 分时通信），两轴均确认后才执行 DMTP 机械回零（默认 60 rpm）。M2 仅在本轮进入回零、见到 L0 并连续三次停稳于 −20 pulse 时兼容零端退让，不改写实测位置。停止、接管、超时或反馈故障中断流程，不自动重试。
- `robot_boot_config.h` 的各轴 `TRAVEL_CONFIRMED` 默认0。原代码的测试脉冲数不是已验证的机械最大行程；填好实测 `MIN/MAX_PULSE` 后才设1。升降/推杆回零还须确认 `HOME_LIMIT_VERIFIED`，本次启动回零成功后才允许定位。
- Humble通信库及独立驱动节点已接入附件命令、ACK/操作关联、轴/舵机遥测话题；
  底盘与可选TB6612由ros2_control适配，激活前核验车型和模块能力。
  新增位置轴仍使用pulse等设备单位，尚未增加机械标定后的joint模型或完整扫查任务控制器。
- 下一步是台架逐模块联调和 ROS 端执行流程验收；编译通过不能代替接线、限位、停止响应及实际反馈验证。

文档保留两份：本 README 用于快速使用，`docs/vehicle_modules.md` 用于模块与硬件资源查询；实现细节见源码注释。厂商资料与许可证保持原样。
# CH11交还底盘后恢复ROS循迹

固件新增0x3C控制权快照，每50ms通过原非阻塞发送队列上报，不修改0x31/0x32布局。
完整帧16字节：`B5 5B 3C seq tick:u32 return_count:u32 owner:u8 version_flags:u8 CRC16`，
整数均小端。`version_flags`高4位为1，低位bit0=遥控在线、bit1=CH11高、bit2=失联后回中锁。
`return_count`只在遥控实际拥有底盘且CH11高位交还时递增；失联释放和仅操作探头不计数。

配套ROS驱动将其发布为 `/duct_robot/driver/control_authority`，并默认加入MCAP录制。
开启循迹参数 `auto_resume_after_remote: true` 后，原先已启用的循迹在遥控接管时暂停，
CH11明确交还且新鲜有效视觉及底盘状态通过检查后从零速继续。
首次启动、人工停用、其他故障和遥控失联不能被CH11自动解除。
需要同时更新并烧录本固件，以及更新ROS消息、驱动、循迹和录包配置。

