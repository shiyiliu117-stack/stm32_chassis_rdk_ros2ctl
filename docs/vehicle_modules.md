# 底盘全部模块资料：接线、参数、协议与调用

核对日期：2026-10-29。对象：`stm32_chassis_rdk_ros2ctl` 当前 CMake 构建使用的源码。
本文记录固件实际配置；板上连接器编号、线色、电源额定值和未接入设备不从源码推测。
快速查阅：接线见第2节，底盘参数见第3节，统一接口见第5节，MD2202见第9节，
CAN见第11节，扫查寄存器见第12节，遥控见第13节，上位机协议见第14～15节，控制权见第16节。
工程目录树、文件夹职责、文件说明和调用关系见第18节。

阶段：模块驱动、VehicleConfig、Robot、串口桥与主循环接入；实机验收仍待完成。
附件初始化只建立通信/状态，不自动回零，不自动启动扫查或输出舵机默认角度。
本轮按用户要求暂不实现虚拟轴，保留协议编号并返回不支持。

## 1. 车型与附件组合

`A5 5A` 参数 `0x0B` 保持 `0=四轮、1=两轮履带`，只表示底盘。
内部 `VehicleProfile` 只选择初始默认模板，配置包含独立的底盘类型、模块位图和机械参数。
复制模板后可自由组合附件，不按两轮/四轮设置附件白名单，也无需为新组合增加车型。
profile 仅保留模板来源，不代表当前模块集合，不是新的串口车型编号，不能直接写进参数 0x0B。

经源码核对，两套工程的 main 都默认选择两轮履带，旧涵道工程附件也未按车型区分。
因此默认模板不照搬旧 main，而按用户于 2026-10-19 明确确认的装配关系定义。
下表“有/无”只表示当前默认装配，并非永久能力限制：

| 配置档 | 底盘 | TB6612 两路 | 扫查电机 | 升降/推杆 | 虚拟轴脉冲 | 两路舵机 | 状态 |
|---|---|---|---|---|---|---|---|
| RDK_TRACKED | 履带 Motor2/4 | 有 | 无 | 无 | 无 | 预留，暂禁用 | 用户确认；符合当前 RDK 启动组合 |
| DUCT_FOUR_WHEEL | 四轮 Motor1～4 | 无 | 有 | 有 | 暂缓 | 无 | 默认模板；实物在线须单独确认 |

两种配置均保留主机通信、遥控、电源控制、底盘控制这些现有基础设施。
舵机改为 TIM1_CH3/PE13、TIM1_CH1/PE9，可与 TIM2 的 TB6612 共存；默认仍不启用。
上电组合由 `robot_boot_config.h` 明确选择，模板不是运行时的唯一装配。
配置已确认不等于设备在线或实车联调完成，必须检查 ready 与反馈有效性。
Humble新增独立 `enable_probe` 装配参数：两驱默认启用、四驱默认禁用，可显式覆盖。
GPIO、hardware、独立驱动与控制器spawner使用同一开关；激活还要核验固件PROBE能力。

## 2. 模块与硬件资源

| 模块 | 外设与引脚 | 地址/功能 | RDK 状态 |
|---|---|---|---|
| RDK 主通信 | USART1，PA9 TX / PA10 RX | 921600，8N1，A5/B5 | 已使用；独立于执行轴总线 |
| SBUS 遥控 | UART5，PD2 RX；初始化还占 PC12 TX | 100000，8E2；极性沿用现有接线 | 已使用 |
| 电源控制 | PC13 / PC14 主电源，PC15 5V | power() 同步控制 | 已使用，不能作为通用 Stop |
| 底盘电机 | FDCAN1，PD0 RX / PD1 TX；TIM3 发送节拍 | 运行时经典 CAN 1 Mbps，电机 ID 1/2/3/4 | 已使用 |
| TB6612 探头 1 | TIM2_CH3 / PA2；PC11 IN1 / PC10 IN2 | 内部编号 0；duty -1000～1000 | 已使用，无编码器反馈 |
| TB6612 探头 2 | TIM2_CH1 / PA0；PE1 IN1 / PE0 IN2 | 内部编号 1；duty -1000～1000 | 已使用，无编码器反馈 |
| 执行轴 RS485 | USART3，PD8 TX / PD9 RX，PB14 DE | 115200，8N1，共用总线 | 按配置初始化，中断收发 |
| 扫查电机 | 上述 RS485，设备协议 DMTP | 从站 1；原点开关接驱动器 X1，不是 STM32 GPIO | `scan_motor.*` |
| 升降/推杆 | 上述 RS485，设备 MD2202 | 一个从站 2；逻辑轴 1=升降，2=推杆 | `lift_motor.*` |
| 虚拟轴脉冲 | 历史 TIM1_CH3 / PE13、PE9 方向 | 不应与新舵机共用 | 本轮不实现 |
| 舵机 1 / 2 | TIM1_CH3 / PE13；TIM1_CH1 / PE9 | 50 Hz，500～2500 us；目标默认170°/80°，初始化不输出 | `servo_control.*` |

### 逐信号接线表

TX/RX 均以 STM32 为参照；以下是芯片端口名，不是接插件针脚号。

| STM32 引脚 | 信号与方向 | 对接设备/用途 |
|---|---|---|
| PA9 | USART1_TX，输出 | RDK/串口转换器 RX |
| PA10 | USART1_RX，输入 | RDK/串口转换器 TX |
| PD2 | UART5_RX，输入 | SBUS 接收机信号，经现有板级极性处理 |
| PC12 | UART5_TX，已占用 | 当前遥控业务不使用发送功能 |
| PD0 | FDCAN1_RX，输入 | CAN 收发器 RXD |
| PD1 | FDCAN1_TX，输出 | CAN 收发器 TXD |
| PA2 | TIM2_CH3 PWM，输出 | TB6612 探头1 PWM |
| PC11 / PC10 | GPIO，输出 | TB6612 探头1 IN1 / IN2 |
| PA0 | TIM2_CH1 PWM，输出 | TB6612 探头2 PWM |
| PE1 / PE0 | GPIO，输出 | TB6612 探头2 IN1 / IN2 |
| PD8 | USART3_TX，输出 | RS485 收发器 DI |
| PD9 | USART3_RX，输入 | RS485 收发器 RO |
| PB14 | RS485_DE，输出 | 高=发送，低=接收；具体 DE、/RE 板级连法待原理图确认 |
| PE13 | TIM1_CH3 PWM，输出 | 舵机1信号 |
| PE9 | TIM1_CH1 PWM，输出 | 舵机2信号 |
| PC13 / PC14 | POWER_EN1 / EN2，输出 | 主电源控制 |
| PC15 | POWER_5V_EN，输出 | 5V 电源控制 |

PA9/PA10 是 MCU UART 信号，不是 RS485 A/B；PD0/PD1 也不是 CAN_H/CAN_L。
外部收发器、信号电平、共地、端接和接插件排列须结合实际板卡确认。
SBUS 代码未启用 UART RX 反相，不能据此认定可以直接接任意接收机的反相信号。
TB6612 没有单独的 STBY GPIO 控制接口；其板上固定连接待原理图确认。
扫查原点开关接驱动器 X1；MD2202 限位接驱动器输入端，当前未映射到 STM32 GPIO。

### 定时器与中断

| 资源 | 配置 | 职责 |
|---|---|---|
| TIM2 | PSC=11、ARR=999；CH3/CH1 | 两路探头 PWM；占空比分辨率1000级 |
| TIM3 | PSC=239、ARR=1999；更新中断 | 底盘 CAN 控制轮询节拍，无外部输出引脚 |
| TIM1 | 按 RCC 实际时钟计算；CH3/CH1 | 舵机50Hz；无 TIM1 中断/DMA，显式命令才输出 |
| USART1、TIM3、FDCAN1 IT0/IT1/CAL | NVIC 优先级(0,0) | 上位机、底盘发送及CAN反馈 |
| UART5、USART3 | NVIC 优先级(1,0) | 遥控和执行轴收发 |

按源码 HSE=24MHz、PLL M=2/N=40/P=1，SYSCLK=480MHz，HCLK=240MHz，
APB1/APB2=120MHz。按复位默认 TIMPRE=0，TIM2/3 时钟为240MHz，
据此推算 TIM2 PWM=20kHz、TIM3 更新周期=2ms；这不是实测结果。
TIM3 中断轮询发送，不应把源码旧注释“1ms”当作每个电机的发送周期。
若时钟或 TIMPRE 改变，应重新计算并实测；TIM1 驱动运行时读取时钟计算50Hz。

### 资源冲突与待确认硬件

- 舵机已从旧 TIM2 移到 TIM1 的 PE13/PE9，不占用 TB6612 的 PA0/PA2。
  TIM1 参数按实际时钟计算50Hz，不能盲用旧 PSC=239；虚拟轴保留资源冲突检查但当前不能启用。
- DMTP、MD2202 共享一个 RS485 管理器；互斥范围是完整请求/应答事务，不只是发送。
- TIM3 必须保留给底盘节拍；当前时钟推算值见上表，实机仍须验证。
- 没有从原两套源码确认独立的涵道风机/负压、泵接口；底盘IMU当前未接入。
  不凭设备名称虚构配置；吸附安全策略另行定义，停车不能默认关闭吸附电源。

## 3. 底盘参数基线

| 参数 | 四轮 | 两轮履带 |
|---|---|---|
| 轮半径 / 左右轮距 | 0.039 m / 0.3014 m | 0.020 m / 0.215 m |
| 电机 | DM-S2325 | DM-S3519，机械减速比已修改 |
| 驱动器减速比 / 实际减速比 | 25 / 25 | 3591/187 / 50 |
| 槽位 M1,M2,M3,M4 的方向系数 | +1,+1,-1,-1 | 0,-1,0,+1（0 表示未使用） |
| 驱动器坐标指令限速 | 39.7935 rad/s | 41.3643 rad/s；实际轮轴约15.89 rad/s |
| CAN 反馈映射 | PMAX=12.5 rad、VMAX=200 rad/s、TMAX=10 Nm | 同左；是编码量程，须与驱动器匹配 |

手动参数默认线速度0.05m/s、角速度0.3rad/s；CH8 的直行挡位另按轮轴1/2/3rad/s选择。
欠压诊断当前开启，活动电机 UV_Value 临时写20V并读回，不自动保存Flash。
这不是母线电压测量；欠压状态9一旦观察到，诊断位保持到STM32重启。

Robot 轮速是真实轮轴 rad/s，位置是真实轮轴 rad。减速比补偿留在 STM32 底盘层做一次，
ROS 和 Robot 入口不能重复缩放。CAN 编码 VMAX 和机械指令限速是不同参数。
底盘几何/减速比默认值与外设通信默认值集中在 `board_parameters.h`，配置和驱动共用。
运行时 A5 几何参数通过原协议保留；配置查询读取实际值，活动状态禁止改变几何。

## 4. VehicleConfig 定义

- `User/config/vehicle_config.h`：车型/模块/资源/校验结果类型；无 HAL 依赖。
- `User/config/vehicle_config.c`：默认模板、启动配置生成、资源表、依赖/冲突/地址/底盘参数校验。
- `User/config/robot_boot_config.h`：选择底盘、启用模块、必需模块、从站地址和装配确认。
- `VehicleConfig_Get(profile)` 取得只读默认模板，不初始化硬件；修改前复制为可写配置。
- `VehicleConfig_SetModules()` 原子校验并更新模块集合；失败保留原配置，集合变化重新标记待确认。
- `VehicleConfig_HasModule()` 只查询启用位，不检查车型，也不代表驱动可用或设备在线。
- `VehicleConfig_Validate()` 检查内部一致性；可用于审查草案，不等于允许开机。
- `VehicleConfig_CheckBoot()` 另外拒绝待确认配置和缺失驱动；仍不证明模块在线或已就绪。

`modules` 是计划启用集合；`required_modules` 是激活必需子集；当前配置保守地全部列为必需。
编译支持、配置启用、初始化成功、反馈新鲜和控制权必须分别记录。
`VEHICLE_MODULES_RDK_CURRENT` 仅保留旧默认装配；`VEHICLE_MODULES_COMPILED` 表示编译模块，不含虚拟轴。
资源表只覆盖已核实的固定接线，修改接线还必须同步修改 CubeMX/HAL，不能只改表。
main 已使用启动配置；默认保持两轮履带+探头电机，添加附件须显式修改启用集合。

例如，在两轮模板上增加扫查电机，不改变车型：

```c
VehicleConfig config = *VehicleConfig_Get(VEHICLE_PROFILE_RDK_TRACKED);
config.scan_node_id = 1U; /* 先核对实际设备地址；不能使用广播地址0。 */
VehicleModuleMask added = VEHICLE_MODULE_BIT(VEHICLE_MODULE_RS485) |
                          VEHICLE_MODULE_BIT(VEHICLE_MODULE_SCAN);
VehicleConfigResult result = VehicleConfig_SetModules(
    &config, config.modules | added, config.required_modules | added);
/* 必须检查 result；成功后也需要重新确认装配，不能直接激活。 */
```

依赖须显式配置，接口不会自动打开总线或其他模块。确认地址、接线与装配后才可清除
`review_required` 并调用 `CheckBoot()`；初始化后还须查询真实设备反馈。
配置只用于启动前，不能在运动中修改。相同原则允许四轮添加 TB6612、两轮添加升降/舵机；
虚拟轴本轮不支持，启用会报告缺失驱动。

## 5. Robot 统一入口契约

`User/app/robot.h/.c` 提供统一入口。不支持的硬件能力明确返回 UNSUPPORTED，而不是成功空实现。

附件驱动和 Robot 附件入口不得按底盘类型分支禁止调用。运行时应检查模块是否启用、
驱动是否支持、设备是否就绪，以及控制权和安全状态；底盘类型仅决定底盘自身参数与运动学。

| 接口组 | 语义 |
|---|---|
| Init / Task / Activate / Deactivate / GetStatus | 初始化不自动回零/运动；Task 非阻塞推进；激活检查必需模块 |
| SetWheelSpeeds / GetWheelFeedback | 固定 M1～M4 顺序；履带未用槽位必须为零；真实轮轴单位 |
| SetProbeDuty / GetProbeFeedback | 两路占空比；反馈是施加命令，不是实测速度/位置 |
| ScanSetProfile / ScanMoveAbsolute / ScanHome / ScanSetCounter / ScanEnable / ScanClearAlarm | pulse、rpm、ms；机械回零与写计数器分离 |
| AuxMoveAbsolute / AuxMoveRelative / AuxHome / AuxStop | MD2202 轴 1/2，位置原始 pulse；位置模式最大速度保留 raw，手册单位矛盾见下 |
| AuxSetVelocityPulseHz / GetAuxFeedback | 有符号pulse/s；位置计数、限位、运动状态分别判定有效性 |
| PulseStart / PulseEnable | 保留接口，当前明确返回UNSUPPORTED |
| ServoSetAngle / ServoStop / GetServoFeedback | deg；TIM1/PE13/PE9；反馈只代表施加目标，不表示实测角度 |
| Stop / GetOperation / Get*Feedback | 停止优先；完成/失败/取消可查询；反馈带有效性和采样时间 |

每个写命令携带来源、请求号、本机接收时间。内部枚举不能直接强转为旧协议 ACK 或 owner，
旧底盘/探头线上控制权 owner=0～4 保持不变；新增附件控制域在内部独立仲裁。同一模块一次只有一个写入来源。
ACCEPTED 不是执行完成；到位必须有新鲜反馈，不能把目标值当实测值。
查询和重复发布缓存命令不能冒充新运动意图，须区分链路心跳与操作源超时。
停止/急停必须能取消普通操作，不能因普通队列忙而丢弃。Stop 不应直接调用 power(0)。
MD2202 没有专用的普通使能寄存器，不能继承旧接口伪成功行为；
速度模式与位置模式的参数单位分开，反馈有效位不得用目标值或发包成功代替。

## 6. Humble 对齐与下一步

1. 保留 USART1 921600、A5 0x0B、B5 0x30～0x3B 的语义。
2. Humble 既有扫查0x40～0x47、升降0x50～0x56保持帧格式；虚拟轴0x48～0x4A返回不支持。
3. A5 切车型走统一入口，活动时拒绝；附件不能随车型隐式切换。
4. 新扩展接口不复用已有编号，具体字段以 `ros2_protocol.h` 为准。
5. Humble通信库及独立节点已接入能力查询、附件命令、ACK/操作关联与轴/舵机状态话题；
   新增轴还没有机械标定后的ros2_control joint模型和专用扫查控制器，任务应用须显式调用。

## 7. 源码依据与待确认项

本次资料核对日期：2026-10-29；设备手册差异沿用既有核对记录，未据此宣称实机验收。

- 目标 RDK：`Core/Src/main.c`、`usart.c`、`tim.c`、`fdcan.c`、`Core/Inc/main.h`，
  `User/drivers/chassis/chassis_motor.*`、`probe_lift_motor.*`、`dm_motor_ctrl.c`。
- 同级旧目录 `stm32_chassis_ctrl_ros2control `（末尾有空格）：对应 Core 文件，
  `User/dmtp_driver.*`、`MD2202.*`、`servo_control.*`、`virtual_axis*`、`rs485_bus.*`。
- ROS：`Duct_Robot_V2_Ros2Control_humble/src/duct_stm32_driver/include/duct_stm32_driver/protocol_defs.hpp`，
  bringup 两个 controller YAML，description 的 `mobile_base.ros2_control.xacro`。

已确认的默认装配：两电机车=达妙 2/4+探头电机，舵机暂不用；四电机车=达妙 1/2/3/4+升降/推杆+扫查电机。
舵机1=PE13/CH3、舵机2=PE9/CH1，均为TIM1；按最新要求，虚拟轴暂缓，不进入启用集合。
待台架确认：执行轴行程、脉冲换算、原点方向/开关；
模块失联时的动作及吸附保持策略。源码支持不等于完成实车联调。

## 8. 本阶段测试

```bash
bash tests/run_host_tests.sh
SANITIZE=1 bash tests/run_host_tests.sh
```

测试包含两种底盘各64种附件组合、控制权过期/急停、CRC/分包/停止优先、
异步RS485真实驱动与模拟设备、舵机时钟/脉宽/单通道输出，以及Robot运行时。
测试不访问硬件；其中 ALL 位图仅模拟未来驱动齐全。编译及模拟通过不等于实物接线与停止响应已验收。

## 9. MD2202 V2.0 手册核对

来源：同级 `LK-MD2202两路微型步进电机驱动器使用说明V2.0.pdf`，
重点核对第 7～10 页使用说明及第 18～24 页寄存器表。
下表是设备寄存器契约；位置/速度/回零/停止/反馈已接入，电流与保持力配置不在本轮接口中。

| 能力 | M1 寄存器 | M2 寄存器 | 契约 |
|---|---|---|---|
| 速度模式 | 0x001C/1D | 0x003C/3D | 有符号 32 位，-100000～100000；第7页说明为脉冲频率；0 减速停 |
| 位置模式最大速度 | 0x001E/1F | 0x003E/3F | 0～100000；单位存在手册内部矛盾，暂保留 raw |
| 相对脉冲移动 | 0x0020/21 | 0x0040/41 | 有符号 32 位 pulse；正反方向由符号决定 |
| 绝对位置移动 | 0x0022/23 | 0x0042/43 | 0～2147483647 pulse；还需限制实际行程 |
| 停止 | 0x0024 | 0x0044 | 0 减速，1 立即；位置模式只能写 1 |
| 复位/寻零 | 0x0025 | 0x0045 | 写 1；会实际运动，不是简单清计数 |
| 限位状态 | 0x0026 | 0x0046 | 0 未触发，1 触发 |
| 运行状态 | 0x0027 | 0x0047 | 0 静止，1 正转，2 反转 |
| 位置计数 | 0x0028/29 | 0x0048/49 | 有符号 32 位 pulse；不证明没有丢步或机构真实到位 |
| 运行电流档 | 0x0012 | 0x0032 | 档位 8 为 H 桥关断；不能直接包装成无状态 enable/disable |
| 停止保持电流 | 0x0019 | 0x0039 | 0 无保持，1 有保持；与停止命令不同 |

### 与旧代码不一致/尚需验证的地方

1. **速度、相对运动、显式寻零及状态查询已接入。** B5 0x56为有符号pulse/s；
   位置模式的最大速度仍保留raw，不能擅自换算成机械速度。
2. **位置模式停止必须写 1。** 旧 `MD2202_Stop_NoWait()` 按 emergency=false 写 0，
   不符合位置模式要求。新驱动统一写1保证位置模式也能停；普通停止与急停均为立即停止，不承诺减速曲线。旧参考工程未修改。
3. **手册的单位存在矛盾。** 第9页最大速度说明为脉冲频率，第19/22页 0x001E/0x003E
   却标“弧度/秒”。不依据其中一处擅自乘 2π、细分数或减速比；应找厂家确认或
   在安全工装上以已知步距角/细分、时间和实际运动量验证。绝对位置换算也须确认丝杆导程等机械参数。
   第8页“步距角÷细分数”与第20/22页位置备注“步距角×细分数”同样不一致，
   不照搬表中乘法计算物理位移。
4. **回零有前提。** 第7～10页要求位置控制设置零点限位或堵转限位并完成复位。
   优先采用可验证的限位开关流程；不在本次初始化阶段自动执行堵转寻零。
   反馈中将限位、运动和原点有效性分别标记，位置值为 0 本身不足以证明原点有效。
5. **通信参数需要预配置。** 出厂是地址 1、9600；本工程期望 MD2202 地址 2、115200、8N1，
   避免与 DMTP 地址 1 冲突。第23页 0x0051=7 明确列出 115200，虽然前部概述只列到 19200。
   不能假设板子已经改好，也不在共用总线上盲发广播修改地址/波特率。
6. **不伪造使能。** 手册未列专用 enable，但有电流/H桥关断与保持电流配置；
   若以后需要这类操作，应明确保存/恢复电流设置及保持力风险，不能仅返回 true。

读写使用 Modbus 功能码 0x03、0x06、0x10；32位量先高寄存器再低寄存器，
每个寄存器高字节在前，CRC 低字节在前。与上位机 B5 负载小端格式不同，必须在驱动层转换。

## 10. 附件串口接口与调用顺序

所有命令为B5协议，字段/长度以 `User/communication/ros2/ros2_protocol.h` 为准。下表编号为十六进制。

| 模块/目的 | 请求 → 反馈 | 说明 |
|---|---|---|
| 扫查电机 | 40曲线、41绝对定位、42停、43使能、44写计数、45查询→46、47清设备报警、57回零 | pulse/rpm/ms；写计数不建立物理原点 |
| 升降/推杆 | 50绝对定位、51停、54查询→55、56速度、58回零、65相对定位 | 轴1升降/2推杆；52普通使能不支持 |
| 舵机 | 59角度、62单路停止、63查询→64 | 编号1/2；目标deg，反馈不是实测角度 |
| 能力与操作 | 5A→5B、5C→5D、5E心跳、5F请求关联 | ACK仅表示接受；操作号用于查询完成/失败 |
| 安全恢复 | 60清整车故障、61解除急停 | 必须显式调用且通过停稳/反馈/权限检查；不恢复旧运动 |
| 轴详细状态 | 66→67 | 0扫查/1升降/2推杆；位置、运动、原点、限位、错误各有有效位 |
| 虚拟轴 | 48/49/4A | 本轮暂停，全部返回UNSUPPORTED |

接入顺序：

1. 修改启动模块集合与地址；位置轴另填写实测行程并确认限位，重新编译。
2. 唯一串口拥有者查询5A，检查configured/compiled/ready/faulted，不把“已编译”当作在线。
3. 明确发送所需回零/使能/运动；初始化不自动执行。未建立参考的轴拒绝定位。
4. 已接受的附件动作，在5A协商后5秒内返回5F操作号；用5C查询，不以ACK判定到位。
5. 长动作每约100ms显式发送5E维持已有附件控制权，超过500ms失联会停止。
   速度意图必须独立更新，不能用心跳复活缓存速度；查询不续租。
6. 使用停止取消操作；发生故障先排除原因，再显式恢复。停车不切断吸附/公共电源。

扫查驱动沿用起速0、运行10rpm、加速100ms、减速0ms及回零60rpm的源工程基线；
非零减速时间当前明确拒绝。MD2202定位最大速度保留raw，不根据手册的矛盾单位擅自换算。
所有软件行程检查都不能替代机械限位、防坠与台架停机响应验收。

## 11. 达妙底盘电机 CAN 协议

运行模式为经典CAN、标准11位ID、1Mbps、BRS关闭。`Core/Src/fdcan.c` 的生成初值
不是最终模式，底盘初始化通过 `bsp_fdcan_set_baud()` 切换为经典CAN。

| 电机槽位 | 电机ID | 速度模式发送ID | 四轮位置 | 两轮位置 |
|---|---|---|---|---|
| Motor1 | 0x01 | 0x201 | 左前 | 不使用 |
| Motor2 | 0x02 | 0x202 | 左后 | 左履带 |
| Motor3 | 0x03 | 0x203 | 右前 | 不使用 |
| Motor4 | 0x04 | 0x204 | 右后 | 右履带 |

| 报文 | CAN ID / 数据 | 说明 |
|---|---|---|
| 速度给定 | 电机ID+0x200；4字节float32小端 | 驱动器坐标rad/s；STM32先完成方向和减速比补偿 |
| 使能 | 电机ID+0x200；`FF FF FF FF FF FF FF FC` | 显式使能当前速度模式 |
| 失能 | 电机ID+0x200；`FF FF FF FF FF FF FF FD` | 撤销驱动使能，与普通停车不同 |
| 普通反馈 | 默认主机ID=0x000；8字节 | 首字节低4位区分电机，上4位为状态 |
| 寄存器读 | 0x7FF；`id_L id_H 33 RID 00 00 00 00` | 返回原始4字节寄存器值 |
| 寄存器写 | 0x7FF；`id_L id_H 55 RID d0 d1 d2 d3` | 值按寄存器float32/uint32解释 |
| 参数保存 | 0x7FF；`id_L id_H AA 01` | 写驱动器Flash；当前默认不自动保存 |

普通反馈按当前解析器展开：

| 字段 | 位/字节 | 编码 |
|---|---|---|
| 电机ID / 状态 | byte0低4位 / 高4位 | 状态9表示驱动器报告欠压 |
| 位置 | byte1～2，16位 | 映射到[-PMAX,+PMAX] |
| 速度 | byte3和byte4高4位，12位 | 映射到[-VMAX,+VMAX] |
| 转矩 | byte4低4位和byte5，12位 | 映射到[-TMAX,+TMAX] |
| MOS / 线圈温度 | byte6 / byte7，各u8 | 原始温度字段 |

位置反馈会回绕，固件按相邻帧差累计多圈；长时间丢帧或断电后不能视为绝对位置。
当前本地映射为PMAX=12.5、VMAX=200、TMAX=10；初始化不读写MAX_SPD/VMAX，
设备实际映射必须与此一致。指令限速另外由 `chassis_motor.h` 约束。
实现：[设备报文](../User/drivers/chassis/dm_motor_drv.c)、[电机管理](../User/drivers/chassis/dm_motor_ctrl.c)、
[底盘运动](../User/drivers/chassis/chassis_motor.c)、[CAN传输](../User/bsp/bsp_fdcan.c)。

## 12. RS485 与扫查电机寄存器

### 共享总线

USART3、115200、8N1，PB14高发送/低接收，中断方式收发，无DMA。
扫查默认地址1，MD2202固定地址2；当前适配器不允许扫查使用地址2。
MD2202须预先配置为地址2和115200，不能直接沿用出厂地址1/9600。

| 功能码 | 请求格式（CRC之外均按字节顺序） | 正常回复 |
|---|---|---|
| 0x03 读寄存器 | addr 03 reg_H reg_L count_H count_L CRC_L CRC_H | addr 03 byte_count data… CRC_L CRC_H |
| 0x06 写单寄存器 | addr 06 reg_H reg_L value_H value_L CRC_L CRC_H | 回显地址、功能码、寄存器和值 |
| 0x10 写多寄存器 | addr 10 reg_H reg_L count_H count_L byte_count data… CRC_L CRC_H | 回显起始地址和寄存器数量 |

CRC16-Modbus初值0xFFFF、多项式0xA001，CRC低字节先发。
16位寄存器内部高字节先发；32位寄存器字序按设备区分，不能直接复制B5负载。
异常回复为功能码置bit7并携带异常码。总线只允许一个完整事务在途。

| 调度参数 | 当前值 |
|---|---|
| 优先级 | 停止 > 普通命令 > 轮询，同级FIFO |
| 队列 | 8项；普通请求最多占5项，预留3项给停止 |
| 帧间静默 / 超时隔离 | 2ms / 100ms |
| 地址2最小发送间隔 | 80ms；停止仍受物理事务和设备间隔约束 |
| 队列等待超时 | 1000ms |
| 扫查请求超时 / 轮询调度间隔 | 50ms / 40ms |
| MD2202请求超时 / 每轴轮询调度间隔 | 60ms / 100ms |
| 反馈过期 | 独立驱动默认1000ms；本工程Robot初始化覆盖为500ms |

轮询间隔是调度基线，不保证每个状态字段都按该周期获得新样本。
停止可撤销排队动作；正在收发的事务要等回复或超时，不能从半帧中间打断插入。
0x03回复不回显寄存器地址，超过隔离期的同地址同长度迟到回复仍有固有歧义。
实现：[总线调度](../User/bsp/rs485_bus.c)、[扫查驱动](../User/drivers/scan/scan_motor.c)、[MD2202驱动](../User/drivers/lift/lift_motor.c)。

### 扫查寄存器

以下记录当前驱动实际访问的寄存器；设备型号标识仍可称DMTP，公共调用统一为 `scan_motor`。

| 地址 | 数量（16位寄存器） | 读写与语义 |
|---|---:|---|
| 0x0004 | 2 | 读实际位置，i32 pulse，低16位寄存器先发 |
| 0x0006 | 2 | 读原始状态，u32，低16位寄存器先发 |
| 0x0096 | 1 | 写起始速度rpm；默认0 |
| 0x0098 | 1 | 写加速时间ms；默认100 |
| 0x0099 | 1 | 写减速时间ms；当前仅接受0 |
| 0x009A | 1 | 写运行速度rpm；默认10 |
| 0x009C | 1 | 写原点输入配置；默认X1、低有效 |
| 0x00A3 | 1 | 读设备报警码 |
| 0x00A4 | 1 | 写0请求清设备报警，之后读回验证 |
| 0x00C8 | 1 | 写256立即停止，保持公共电源 |
| 0x00C9 | 1 | 写回零配置并启动；默认反向、60rpm |
| 0x00D0 | 2 | 写绝对目标，i32 pulse，低16位寄存器先发 |
| 0x00D2 | 2 | 写位置计数，i32 pulse，低16位寄存器先发 |
| 0x00D4 | 1 | 写0使能，写1失能；与上层bool含义相反 |
| 0x00D6 | 2 | 读转速，i32，高16位寄存器先发，单位0.01rpm |

例如32位值0x11223344：扫查位置/目标在线数据为 `33 44 11 22`；
扫查转速、MD2202的32位量在线数据为 `11 22 33 44`。
普通定位依次写完整缓存曲线，再写目标；某一步失败则不写目标。
回零流程检查X1、等待停稳、检查报警、写零并重新读取位置/状态，默认总超时30s。
单独写计数器不建立物理原点；状态bit15不作为可靠回零完成依据。
`running_state=(raw_status>>8)&3`，值3对应运行，值0对应停止；bit12表示到位。

## 13. TB6612、舵机、电源与遥控

| 模块 | 控制量 | 当前行为与反馈 |
|---|---|---|
| 探头1/2 | 各i16 duty，-1000～1000 | 正值IN1高/IN2低，负值相反；零值PWM清零、方向脚均低；换向前先清零 |
| 舵机1/2 | 0～180°有限浮点数 | 50Hz，500～2500us线性映射；目标/输出配置可查，无实测角度 |
| 电源 | `power(0/1)` | PC13/14/15同步低/高；主程序上电会执行power(1)并等待1s |

探头内部编号0/1对应对外“探头1/2”；B5命令一次携带两路duty，没有单独轴编号。
探头反馈只表示施加的PWM；当前未接编码器、堵转电流或位置传感器。
舵机初始化只暂存170°/80°，不输出；`Robot_ServoSetAngle()` 显式驱动指定通道，
`Robot_ServoStop()` 仅撤销该通道PWM。撤销信号不等于切舵机电源或实测机械停稳。
电源不是普通停车接口；当前没有单独的风机调速、负压传感器、耦合液泵或底盘IMU运行接入；IMU解析/初始化接口已独立实现，见第19节。

### SBUS 接收

UART5为100000、8E2；HAL使用9位字长加偶校验，对应8位有效数据。
帧长25字节，帧头0x0F；当前接收器不把最后一个字节强制校验为0x00。
当前解析前12路11位通道，其余槽位置中；通道值按 `raw*5/8+874` 转换，
低/中/高阈值为1350/1350～1650/1650。

| 遥控通道 | 用途 |
|---|---|
| CH1 / CH2 | 转向 / 前后直行 |
| CH3 / CH4 | 探头1 / 探头2正反转，固定50%duty，中位停止 |
| CH5 | 高位定速前进、低位后退，中位退出定速；回中不自动交权 |
| CH7 | 高位使能底盘、低位停车失能，中位保持 |
| CH8 | CH2/CH5直行速度挡，真实轮轴1/2/3rad/s |
| CH11 | 持续回中至少500ms且至少5个有效帧后，人工低→高申请交还；高位不禁止再次接管 |

byte23 bit2=丢帧、bit3=接收机failsafe；触发后停车，不使用失控预置通道值。
200ms没有有效SBUS帧即触发失联保护；恢复后需连续5帧运动通道回中再允许接管。
不能以仲裁层2500ms租约替代这个200ms保护。

回中只停车并保留遥控占用。CH11交还需在线、无重接管锁/故障、底盘反馈新鲜停稳且停止事务完成；
失败的低→高边沿立即作废，须重新拨动。交还成功不启动车辆，ROS上位机仍须人工启动循迹。
失联/故障释放不算人工交还；链路恢复保留原遥控占用，不能用回中或重连自动恢复。
当前SBUS只绑定底盘和TB6612探头，未给扫查、升降、推杆、舵机绑定遥控通道。
实现：[遥控与参数](../User/communication/remote/sbus_remote.c)、[探头驱动](../User/drivers/probe/probe_lift_motor.c)、[舵机驱动](../User/drivers/servo/servo_control.c)。

## 14. RDK ↔ STM32：A5 参数协议

USART1为921600、8N1，与B5共线，由同一个上位机串口拥有者处理。
固定8字节：`A5 5A cmd id value_L value_H CRC_L CRC_H`。
cmd=0x01设置、0x02查询、0x81应答；value为u16小端。
CRC16-Modbus覆盖前6字节，初值0xFFFF、多项式0xA001，CRC低字节先发。

| 参数ID | 内容 | 单位/取值 |
|---|---|---|
| 0x01 | 手动线速度 | mm/s，1～300；默认50 |
| 0x05 | 手动角速度 | mrad/s，50～3000；默认300 |
| 0x0B | 底盘构型 | 0四轮、1两轮履带；不改变附件集合 |
| 0x0C | 轮半径 | 整数mm，5～300 |
| 0x0D | 左右轮距 | 整数mm，50～2000 |
| 0x1D | 履带转向内外侧速度比 | 千分比，0～1000；默认300 |

SET和GET均返回0x81及实际参数值；没有错误码，设置被拒绝时返回未改变的值。
活动状态下禁止改构型/几何。四轮默认301.4mm由固件浮点基线保存，
A5轮距字段只有整数精度，查询或回写不能表示0.4mm小数部分。
参数接口没有通用“保存到Flash”命令，不能把运行时设置当成掉电保存。

## 15. RDK ↔ STM32：B5 控制与反馈协议

帧：`B5 5B command:u8 sequence:u8 payload CRC_L CRC_H`，无长度字段。
command决定固定总长；表中长度含4字节头和2字节CRC。
payload的多字节整数和IEEE754 float32均小端；CRC16-Modbus覆盖头到payload末尾。
本文 `u8/u16/u32/u64` 为无符号整数，`i16/i32` 为有符号整数，`f32` 为浮点；
逗号表示字段发送顺序。flags和保留位只按当前定义使用，bool只能0/1。

### 底盘、探头与诊断

| 命令 | 方向 | 总长 | payload顺序 / 用途 |
|---|---|---:|---|
| 0x30 | RDK→STM32 | 15 | M2:f32,M4:f32,flags:u8；真实轮轴rad/s |
| 0x33 | RDK→STM32 | 23 | M1～M4各f32,flags:u8；真实轮轴rad/s |
| 0x38 | RDK→STM32 | 10 | 探头1:i16,探头2:i16；duty千分比 |
| 0x3A | RDK→STM32 | 8 | sync_id:u16 |
| 0x31 | STM32→RDK | 30 | status:u16,M2/M4速度各f32,M2/M4位置各f32,fault:u16,tick:u32 |
| 0x32 | STM32→RDK | 46 | M1～M4速度各f32,M1～M4位置各f32,fault:u16,status:u16,tick:u32 |
| 0x34 | STM32→RDK | 32 | 阈值有效掩码:u8,欠压锁存掩码:u8,4路阈值各f32,4路状态各u8,tick:u32 |
| 0x35 | STM32→RDK | 32 | 活动掩码:u8,反馈有效掩码:u8,4路转矩各f32,4路状态各u8,tick:u32 |
| 0x36 | STM32→RDK | 20 | index:u8,motor_id:u16,RID:u8,type:u8,valid:u8,raw:u32,tick:u32 |
| 0x37 | STM32→RDK | 20 | 活动掩码:u8,反馈有效掩码:u8,4路MOS温度各u8,4路线圈温度各u8,tick:u32 |
| 0x39 | STM32→RDK | 12 | duty1:i16,duty2:i16,owner:u8,flags:u8；无tick |
| 0x3B | STM32→RDK | 24 | sync_id:u16,rx_time_us:u64,tx_time_us:u64 |
| 0x7F | STM32→RDK | 10 | 原命令:u8,result:u8,detail:u16；ACK |

0x30/33 flags bit0请求使能、bit1停车，其余位必须0；构型不匹配会拒绝。
速度单位rad/s、位置rad、转矩Nm，均按当前轮向约定解释；阈值单位V，不是电压测量。
0x31/32的fault均用四个4位字段依次对应M1～M4；履带只使用M2/M4对应位。
status bit0底盘使能、bit1 ROS2活动、bit2履带标志，bit3～7为安全状态，bit8～15为故障码。
安全位和故障码见 [robot_safety_manager.h](../User/control/robot_safety_manager.h)，勿自行扩展解释。
0x36 index=0～3对应M1～M4，type=0浮点/1无符号整数；valid=0表示读取失败。
0x39 owner沿用0空闲、1遥控、2 ROS2底盘、3 ROS2探头、4急停的编号，
该帧flags bit0=探头由ROS2控制、bit1=由遥控控制。

0x31/32、35、37、39按50ms调度，0x34按500ms调度，0x36按寄存器轮询事件发送。
周期tick是组包快照毫秒时间；0x36保留CAN寄存器回复采集时刻。
0x3B的rx_time_us是请求最后一字节到达时间，tx_time_us是应答开始发送前时间。
周期sequence各类型独立递增；不要把不同帧类型混算丢帧，也不要把组包时间当所有传感器采样时刻。

### 扫查、升降/推杆与舵机

| 命令 | 方向 | 总长 | payload顺序 / 用途 |
|---|---|---:|---|
| 0x40 | RDK→STM32 | 14 | start:u16,accel_ms:u16,decel_ms:u16,run:u16；速度rpm |
| 0x41 / 44 | RDK→STM32 | 10 | pulse:i32；扫查绝对定位 / 写计数 |
| 0x42 / 43 | RDK→STM32 | 7 | emergency:u8 / enable:u8；扫查停止 / 使能 |
| 0x45 / 47 / 57 | RDK→STM32 | 6 | 空；扫查查询 / 清设备报警 / 回零 |
| 0x46 | STM32→RDK | 19 | position:i32,rpm:i16,raw_status:u16,flags:u8,tick:u32 |
| 0x50 / 65 | RDK→STM32 | 15 | axis:u8,pulse或delta:i32,speed_raw:u32；绝对 / 相对定位 |
| 0x51 / 52 | RDK→STM32 | 8 | axis:u8,emergency或enable:u8；停止 / 不支持的使能 |
| 0x54 / 58 | RDK→STM32 | 7 | axis:u8；辅助轴查询 / 回零 |
| 0x55 | STM32→RDK | 17 | axis:u8,position:i32,valid:u8,reserved:u8=0,tick:u32 |
| 0x56 | RDK→STM32 | 11 | axis:u8,velocity:i32；有符号pulse/s |
| 0x59 | RDK→STM32 | 11 | servo:u8,angle:f32；角度deg |
| 0x62 / 63 | RDK→STM32 | 7 | servo:u8；单路停止 / 查询 |
| 0x64 | STM32→RDK | 16 | servo:u8,flags:u8,applied_angle:f32,applied_tick:u32 |

辅助轴axis=1升降、2推杆；servo=1对应PE13、2对应PE9。
0x46 flags bit0位置有效、bit1速度有效、bit2原始状态有效、bit3运行、bit4到位，
bit5/6为旧虚拟轴状态且当前恒0。0x46仅携带原始状态低16位，完整字段以Robot缓存为准。
0x55 valid表示计数有效，不表示机构真实到位。
0x64 flags bit0命令有效、bit1输出启用；角度和时间戳是施加命令，不是传感器测量。
0x46/55在模块已配置时按100ms调度，并支持查询；0x64只响应0x63，不周期发送。
0x48/49/4A虚拟轴命令保留17/7/6字节长度，但当前均返回不支持；0x52同样不支持。

### 能力、操作跟踪与安全恢复

| 命令 | 方向 | 总长 | payload顺序 / 用途 |
|---|---|---:|---|
| 0x5A | RDK→STM32 | 6 | 空；能力查询及扩展协商 |
| 0x5B | STM32→RDK | 26 | version:u8=1,chassis:u8,flags:u16,configured/compiled/ready/faulted各u32 |
| 0x5C | RDK→STM32 | 10 | request_id:u32；查询操作 |
| 0x5D | STM32→RDK | 20 | request_id:u32,state:u8,result:u8,detail:u16,tick:u32,reserved:u16=0 |
| 0x5E | RDK→STM32 | 10 | modules:u32；续已有控制权，不刷新运动意图 |
| 0x5F | STM32→RDK | 12 | 原命令:u8,result:u8,request_id:u32；seq回显原请求 |
| 0x60 / 61 | RDK→STM32 | 6 | 空；清整车故障 / 解除急停锁存 |
| 0x66 | RDK→STM32 | 7 | id:u8；0扫查、1升降、2推杆 |
| 0x67 | STM32→RDK | 22 | id:u8,flags:u8,position:i32,error:u32,sample_tick:u32,reserved:u16=0 |

0x5B chassis=0四轮/1履带，flags bit0已激活、bit1急停锁存。
0x5D state=0未知、1待执行、2运行、3成功、4失败、5取消；result为协议结果码，
不是可以直接强转发送的Robot内部枚举。
0x5F仅在有效0x5A协商后5秒内，对已接受且有操作记录的附件写请求发送；
底盘/探头流式指令、查询、心跳、0x60/61均不发送0x5F。
0x60/61仅回ACK，必须通过停稳、反馈和权限检查，成功后不恢复旧动作。

0x67 flags：bit0位置有效、bit1运动状态有效、bit2运动中、bit3回零状态有效、
bit4已回零、bit5限位有效、bit6限位激活、bit7错误有效。
反馈年龄大于500ms全部flags清零；没有有效位的数据只能看作缓存，不能作为控制依据。

| ACK result | 含义 | ACK detail | 含义 |
|---:|---|---:|---|
| 0 | 已接受 | 0 | 常规 |
| 1 | 拒绝 | 1 | 未就绪 |
| 2 | 不支持 | 2 | 反馈过期 |
| 3 | 忙 | 3 | 配置错误 |
| 4 | 参数错误 | 4 | 无控制权 |
| 5 | 执行失败 | 5 | RX队列满 |
| 6 | 安全锁定 | 6 / 7 | 分发前取消 / 命令过期 |

result和detail是两个独立字段，表格同行不代表只能配对使用。
所有ACK的“接受”都不等于到位；先用0x5F关联操作号，再用0x5C和有效反馈判定结果。
定义：[ros2_protocol.h](../User/communication/ros2/ros2_protocol.h)；实际组包/分发：[ros2control_bridge.c](../User/communication/ros2/ros2control_bridge.c)。

## 16. 模块位图、控制权与保护

能力反馈和心跳的模块位图使用相同编号：

| bit / 掩码 | 模块 | 控制域 |
|---|---|---|
| 0 / 0x001 | POWER电源 | 基础服务，无运动域 |
| 1 / 0x002 | HOST_LINK主机通信 | 基础服务 |
| 2 / 0x004 | REMOTE遥控接收 | 基础服务 |
| 3 / 0x008 | CHASSIS底盘 | 全部活动轮共用 |
| 4 / 0x010 | PROBE探头电机 | 两路共用控制权 |
| 5 / 0x020 | RS485总线 | 基础服务 |
| 6 / 0x040 | SCAN扫查 | 单独控制域 |
| 7 / 0x080 | AUX_AXES升降/推杆 | 两轴共用控制权，各轴独立运动/停止/速度意图监视 |
| 8 / 0x100 | PULSE虚拟轴 | 仅预留，当前不支持 |
| 9 / 0x200 | SERVO舵机 | 两路共用控制权，可单路停止 |

当前默认启用掩码0x01F，编译能力掩码0x2FF；compiled不等于configured，也不等于ready。
心跳只能选择已启用且已拥有的执行器模块，不能拿电源/通信等服务位申请控制权。
底盘构型与模块组合独立；同一控制域只允许一个来源，不同域可以分别属于ROS2或人工。
安全锁定优先于普通控制；人工来源可以抢占ROS2，ROS2不能反向抢占人工。
SBUS当前只实际绑定底盘和探头；其余域虽支持统一来源仲裁，尚无对应遥控动作映射。

| 保护项 | 当前规则 |
|---|---|
| ROS2底盘/探头控制权 | 300ms未刷新则停止并释放对应域 |
| ROS2附件控制权 | 500ms；长动作需显式心跳续租 |
| 连续速度意图 | 最多500ms；附件心跳不能延长旧速度意图 |
| 新命令有效期 | 本机接收时间起500ms；过期拒绝，停止有独立通路 |
| 反馈年龄 | Robot及轴详细反馈以500ms为上限；按字段有效性判断 |
| 轴动作总超时 | 30s；具体运行结果还需操作记录和反馈 |
| 停止优先 | 接收队列取消同执行器旧动作，RS485停止优先于普通命令/轮询 |
| 恢复 | 显式清故障/解急停，检查停止已确认，不自动恢复旧目标 |

普通Stop不切公共电源，底盘停车与显式失能有不同语义。
升降/推杆当前统一写立即停1，不承诺减速停车；舵机停止仅撤销PWM。
软件行程和超时是当前代码的保护边界，实际制动距离和机械限位仍待台架验证。
实现：[仲裁](../User/control/control_authority.c)、[Robot运行时](../User/app/robot.c)、[安全状态](../User/control/robot_safety_manager.h)。

## 17. 配置入口与联调顺序

| 要修改的内容 | 源码入口 |
|---|---|
| 上电车型、模块、必需模块、站号、行程与限位确认 | [robot_boot_config.h](../User/config/robot_boot_config.h) |
| 串口波特率、两种底盘几何/减速比基线 | [board_parameters.h](../User/config/board_parameters.h) |
| 底盘指令限速、方向、手动参数 | [chassis_motor.h](../User/drivers/chassis/chassis_motor.h) |
| CAN映射范围、欠压诊断 | [dm_motor_ctrl.h](../User/drivers/chassis/dm_motor_ctrl.h) |
| UART引脚/格式、定时器、CAN、GPIO | [Core/Src](../Core/Src)、[main.h](../Core/Inc/main.h) |
| 扫查/MD2202默认超时、轮询、回零参数 | [scan_motor.c](../User/drivers/scan/scan_motor.c)、[lift_motor.c](../User/drivers/lift/lift_motor.c) |
| 舵机频率、脉宽与角度接口 | [servo_control.h](../User/drivers/servo/servo_control.h) |
| 独立模块组合与依赖检查 | [vehicle_config.c](../User/config/vehicle_config.c) |
| 统一调用和单位约定 | [robot.h](../User/app/robot.h) |
| 上位机命令号、长度、CRC与字段 | [ros2_protocol.h](../User/communication/ros2/ros2_protocol.h) |

当前所有轴的TRAVEL_CONFIRMED默认0、MIN/MAX默认0；这些占位值不是可用机械行程。
MD2202另有HOME_LIMIT_VERIFIED默认0；确认零端开关后设置，仍须本次启动显式回零成功。
所有pulse到毫米的换算还需细分、传动比、丝杆导程或同步带参数，当前资料不编造换算系数。

联调按以下顺序进行：

1. 核对供电、收发器、引脚与地址；在启动配置中只启用实际接入模块。
2. 填写并确认各轴实测行程、方向和零端开关；编译与无硬件测试通过后再单独安排烧录。
3. 唯一串口进程查询A5车型和B5能力，确认configured、ready与faulted；不能只检查compiled。
4. 逐模块显式使能/回零/低速运动，验证反馈有效性、停止、失联及人工接管。
5. ROS2附件命令入口为 `/duct_robot/control/accessory`，结果为
   `/duct_robot/driver/command_result`，状态为 `/duct_robot/telemetry/axis` 和
   `/duct_robot/telemetry/servo`；由应用显式管理操作查询与续租，再进行完整扫查联调。

初始化顺序为：配置校验→GPIO/通信/定时器→公共电源→底盘初始化→桥接与Robot→行程配置→开放接收。
主循环依次调用 `Sbus_Remote_Task()`、`Robot_Task()`、`Ros2Control_Task()`，当前不依赖FreeRTOS。
TIM1由舵机按需初始化；`.ioc`尚未完整同步，不能直接重新生成覆盖当前Core实现。
这份资料按源码整理，未证明设备接线、实际转向、行程、限位或物理停止响应已验收。

## 18. 工程结构、文件和文件夹说明

### 目录总览

以下为发布源码目录，厂商库只展开主要层级；本地构建与运行缓存不入库。
本工程以C11和启动汇编构建，各模块采用 `.c/.h`、结构体和函数接口组织。
业务代码已在 `User/` 按职责分目录；自研设备位于小写 `User/drivers/`，与根目录ST原厂 `Drivers/` 区分。

```text
stm32_chassis_rdk_ros2ctl/
├── README.md                     快速使用、编译与注意事项
├── docs/
│   ├── vehicle_modules.md        本资料：模块、引脚、协议、工程结构
│   └── vendor_links.txt          达妙厂商资料来源索引
├── Core/
│   ├── Inc/                      应用入口、外设、中断及HAL配置头文件
│   └── Src/                      main、外设初始化、中断、系统与C库适配
├── User/
│   ├── CMakeLists.txt            业务源码显式清单；BSP已链接，解析器暂不链接
│   ├── app/                     Robot统一入口、运行时、I/O转发
│   ├── config/                  板级参数、启动装配、车型模板与资源校验
│   ├── control/                 分域控制权、租约与安全保护
│   ├── communication/
│   │   ├── ros2/                RDK的B5协议解析、通信桥；A5接入仍见remote
│   │   └── remote/              SBUS遥控及既有USART1/A5回调
│   ├── drivers/
│   │   ├── chassis/             底盘运动、达妙电机管理与设备协议
│   │   ├── probe/               TB6612探头电机
│   │   ├── scan/                横杆扫查电机
│   │   ├── lift/                MD2202升降/推杆
│   │   ├── servo/               TIM1舵机
│   │   └── imu/                 DETA40-A解析/软件初始化已实现，未运行接入
│   └── bsp/                     FDCAN、RS485、延时、定时器计算
├── archive/
│   └── User/                    原有3份历史备份，不编译
├── Drivers/
│   ├── CMSIS/                    Cortex-M7与STM32H7器件定义
│   └── STM32H7xx_HAL_Driver/      ST原厂HAL/LL库，Inc头文件、Src实现
├── cmake/
│   ├── gcc-arm-none-eabi.cmake    GNU Arm交叉编译工具链
│   ├── starm-clang.cmake          STARM Clang工具链备选配置
│   └── stm32cubemx/
│       └── CMakeLists.txt        Core、启动汇编、HAL源码及器件宏清单
├── tests/
│   ├── run_host_tests.sh         全部无硬件测试入口
│   ├── test_*.c / *.h / *.sh     配置、控制权、协议、RS485和Robot测试
│   ├── rs485_stubs/              主机测试所用HAL替身
│   └── servo/                    舵机测试、运行脚本及mock/tim.h
├── tools/
│   ├── inspect_robot.py          只读查询帧生成、串口查询和解析自测
│   └── legacy/duct_web_client.html  早期外部Bridge网页工具（未验收当前协议兼容性）
├── CMakeLists.txt                顶层构建入口，装配CubeMX与User子目录
├── CMakePresets.json             Debug/Release、Ninja、GNU工具链预设
├── startup_stm32h723xx.s          复位入口与中断向量表
├── STM32H723XG_FLASH.ld           Flash/RAM布局、代码数据段和故障保留段
├── stm32_chassis_ctrl.ioc         CubeMX配置，尚未完整同步当前实现
├── flash.sh                      编译后经ST-Link/OpenOCD烧录并复位
├── .clangd                       clangd编译数据库路径配置
└── .gitignore                    Git忽略规则
```

### User：配置、统一控制与驱动文件

下表路径均相对 `User/`；`xxx.c/.h` 表示同目录下的实现和头文件。
头文件引用从User根开始，例如 `#include "app/robot.h"`，不依赖多个同名搜索目录。
`User/CMakeLists.txt`显式登记18个业务源文件（含未自动启用的CAN2 BSP），不使用递归GLOB；
新增驱动在实现并审阅接入前不自动编译。IMU纯软件解析已独立实现/测试，但尚未登记进运行固件，见第19节。

本轮是文件归位与引用迁移，不改变函数、协议、参数或调度。目录表达职责，不声称
已消除历史耦合：remote仍兼有USART1/A5回调，chassis_motor仍含运动控制，
安全状态实现仍在control_authority.c；这些职责拆分留待单独审阅。

| 文件 | 职责 | 常见修改场景 |
|---|---|---|
| `config/board_parameters.h` | 串口波特率、轮半径、轮距、减速比的共享基线 | 更换通信速率或底盘机械参数 |
| `config/robot_boot_config.h` | 本次固件实际启用车型/模块、必需模块、地址、行程和限位确认 | 改实际装配，从这里开始 |
| `config/vehicle_config.c/.h` | 默认模板、模块位图、依赖、引脚资源及启动校验 | 新增模块或修改资源分配 |
| `app/robot.c/.h` | 模块统一调用入口；激活、控制权门禁、反馈、动作记录、停止与超时 | 上层调用设备或扩展整车控制流程 |
| `app/robot_io.h` | 声明Robot的HAL串口回调入口，实现位于robot.c | 将USART3收发/错误事件接入总线 |
| `control/control_authority.c/.h` | 分域控制权申请、人工抢占、释放、租约；同一.c还实现RobotSafety函数 | 调整来源优先级或控制域策略 |
| `control/robot_safety_manager.h` | 安全状态、故障码和锁存API声明；无同名.c | 查询/扩展故障码，实现在control_authority.c |
| `communication/ros2/ros2_protocol.c/.h` | B5帧CRC、长度、端序、流式解码、队列与字段校验 | 增加命令或修改帧格式 |
| `communication/ros2/ros2control_bridge.c/.h` | B5命令到Robot的分发、ACK、反馈组包、发送队列、时间同步 | 接入ROS通信和新增反馈 |
| `communication/remote/sbus_remote.c/.h` | UART5 SBUS、USART1的A5参数处理、串口HAL回调及遥控动作 | 遥控通道、失联处理、A5参数 |
| `drivers/chassis/chassis_motor.c/.h` | 两轮/四轮底盘运动、方向补偿、减速比、限速及TIM3发送节拍 | 调整轮速和底盘运动学 |
| `drivers/chassis/dm_motor_ctrl.c/.h` | 达妙电机对象管理、反馈分发、参数读回、欠压和新鲜度诊断 | 驱动器配置与CAN反馈管理 |
| `drivers/chassis/dm_motor_drv.c/.h` | 达妙CAN报文打包/解析，速度、使能、寄存器等底层操作 | 修改达妙设备协议实现 |
| `bsp/bsp_imu_can.c/.h` | FDCAN2配置/启停、中断取帧、64帧队列、接收统计；ISR/回调已连接但通知/NVIC关闭 | 下一步主循环消费、解析，再显式启用接收 |
| `bsp/bsp_fdcan.c/.h` | CAN波特率、滤波、帧发送接收及HAL回调 | 修改CAN传输配置 |
| `drivers/imu/imu_can.h`、`drivers/imu/imu_can.c` | DETA40-A纯解析：8类标准CAN报文、5个对外接口（含软件初始化）、逐项新鲜度和诊断；已独立测试，暂不链接固件 | BSP初始化/启停接口已写好但未调用；下一步再逐步接入接收流程 |
| `drivers/probe/probe_lift_motor.c/.h` | 两路TB6612方向/PWM及施加命令缓存 | 探头直流电机；不是MD2202升降轴 |
| `bsp/rs485_bus.c/.h` | USART3共享异步事务、DE控制、CRC、队列、取消和超时 | 总线调度及新RS485设备接入 |
| `drivers/scan/scan_motor.c/.h` | 扫查电机寄存器、曲线、定位、原点与报警状态机 | 横杆扫查轴控制 |
| `drivers/lift/lift_motor.c/.h` | MD2202两路轴的定位、速度、回零、限位与停止 | 升降/推杆控制 |
| `drivers/servo/servo_control.c/.h` | TIM1两路舵机角度到PWM、通道启停、状态和时钟故障检查 | 舵机控制与脉宽标定 |
| `bsp/timer_accessories.c/.h` | 纯计算定时器PSC/ARR、脉宽到计数值转换 | 定时器频率和精度计算 |
| `bsp/delay.c/.h` | DWT微秒延时及毫秒辅助延时 | 底层短延时，不能用来阻塞等待轴到位 |

这里的文件名有三个易混淆之处：`probe_lift_motor`是TB6612探头电机，`lift_motor`才是MD2202；
`robot_safety_manager.h`的实现实际在 `control_authority.c`；`ros2control_bridge`是STM32串口桥，
ROS2的 `hardware_interface` 插件在上位机工程，不在这个固件工程里。

### Core：启动、外设和中断文件

| 文件 | 职责 |
|---|---|
| `Core/Src/main.c` | 系统时钟、启动装配、外设与电源初始化，主循环调度，TIM回调转发 |
| `Core/Inc/main.h` | 全局引脚宏、电源宏、错误处理和故障诊断声明 |
| `Core/Src/gpio.c`、`Core/Inc/gpio.h` | 电源、TB6612方向、RS485 DE的GPIO初始化 |
| `Core/Src/usart.c`、`Core/Inc/usart.h` | USART1、USART3、UART5的句柄、格式、GPIO复用与NVIC |
| `Core/Src/tim.c`、`Core/Inc/tim.h` | TIM2/TIM3配置；TIM1舵机按需初始化、时钟查询和通道输出 |
| `Core/Src/fdcan.c`、`Core/Inc/fdcan.h` | FDCAN1初始配置、引脚和中断；最终经典CAN模式由bsp层设置 |
| `Core/Src/stm32h7xx_it.c`、`Core/Inc/stm32h7xx_it.h` | UART/CAN/TIM中断入口、SysTick；CPU异常记录和复位处理 |
| `Core/Src/stm32h7xx_hal_msp.c` | HAL全局底层初始化；各外设专用MSP还分布在对应外设.c |
| `Core/Inc/stm32h7xx_hal_conf.h` | HAL组件选择、振荡器常量等编译配置 |
| `Core/Src/system_stm32h7xx.c` | SystemInit、SystemCoreClock等CMSIS系统支持 |
| `Core/Src/sysmem.c` | C库堆分配的_sbrk适配 |
| `Core/Src/syscalls.c` | C库系统调用弱接口；不等于已经实现UART日志输出 |

`startup_stm32h723xx.s` 的复位流程初始化运行环境并进入main；链接脚本决定Flash/RAM段位置，
其中 `.noinit.fault_record` 保存软件复位前的异常记录，不保证掉电保存。
当前Core有手工集成内容；修改外设时要同时核对 `.ioc`、引脚资源表和中断转发。

### 测试、工具和辅助文件

| 文件/文件夹 | 作用与范围 |
|---|---|
| `tests/run_host_tests.sh` | 汇总无硬件测试，产物写/tmp，不烧录、不连接串口 |
| `tests/test_imu_rx_wiring.py` | 检查真实Core向量、唯一HAL回调、CAN1分支和CAN2禁止自动恢复；不替代硬件验证 |
| `tests/test_bsp_imu_can.c`、`tests/imu_stubs/fdcan.h` | 真实BSP配合HAL替身验证23个场景：资源、生命周期、帧校验、队列/预算/回绕和故障；不接硬件 |
| `tests/test_imu_can.c` | IMU纯解析的固定字节向量、错误输入、独立新鲜度、回绕与随机帧测试；不使用HAL |
| `tests/test_user_layout.py` | 检查User分层、头文件引用、源码清单和备份隔离，防止整理后路径失效 |
| `tests/test_vehicle_config.c` | 配置模板、模块组合、依赖、冲突与启动校验 |
| `tests/test_control_authority.c` | 分域控制、抢占、续租、超时和急停 |
| `tests/test_ros2_protocol.c` | CRC、分包/粘包、长度、字段、停止优先和扩展反馈编码 |
| `tests/test_rs485_motors.c` | 真实RS485/扫查/MD2202驱动配合模拟收发器和设备测试 |
| `tests/test_robot_runtime.c`、`test_robot_runtime.sh` | Robot运行时、控制权、动作记录、反馈、停止与恢复测试 |
| `tests/test_robot_adapters.h`、`tests/rs485_stubs/main.h` | 主机测试用替身与HAL类型，不编入实机固件 |
| `tests/servo/` | 舵机定时器计算、脉宽、独立通道输出/停止测试；mock只用于测试 |
| `tools/inspect_robot.py` | 默认生成只读查询帧；--self-test自测；--port才实际访问串口 |
| `tools/legacy/duct_web_client.html` | 浏览器WebSocket页面，依赖外部Python Bridge，不直接实现STM32的A5/B5串口栈 |
| `docs/vendor_links.txt` | 厂商资料来源索引，不作为当前装配/参数的唯一依据 |
| `build/`、`out/`（不入库） | 自动生成缓存、对象、可执行固件和索引；不是应修改的源码 |
| `data/`（不入库） | 本地记忆/流状态数据库，未列入固件CMake，不是板载日志或Flash分区 |

网页中的默认半径40mm、轮距300mm与当前两种底盘基线不一致；它不能直接作为本工程配置依据，
网页及外部Bridge对当前新增附件协议的兼容性尚未验收。
发布版 `.clangd` 默认指向 `build/LinuxDebug/compile_commands.json`，与 README 的 Make 构建命令一致；
若改用 Ninja Debug 预设，应自行调整为对应构建目录。
这些是开发工具路径，不改变实际编译参数。

以下3份历史备份已从 `User/` 移到 `archive/User/`，内容保留，文件名不变：

- `probe_lift_motor.h.orig`：探头头文件旧副本。
- `sbus_remote.c.bak_20261013_before_ch5_gear`：CH5挡位调整前备份。
- `sbus_remote.c.bak_20261013_before_failsafe`：失控保护调整前备份。

业务清单现在位于 `User/CMakeLists.txt`，这些备份没有被编入固件；不要将其作为当前实现参考。

### 实际调用关系与修改入口

```text
启动：startup → SystemInit/C库初始化 → main → 配置校验与HAL初始化 → Robot_Init
主循环：Sbus_Remote_Task → Robot_Task → Ros2Control_Task → 下一轮

RDK控制：USART1中断 → A5/B5收包 → 主循环解析/分发 → Robot控制与安全门禁
SBUS控制：UART5中断 → 帧与失联检查 → 遥控动作/控制权申请 → Robot

Robot控制/反馈
├── 底盘：chassis_motor → dm_motor_ctrl/dm_motor_drv → bsp_fdcan → FDCAN1
├── 探头：probe_lift_motor → TIM2 PWM + 方向GPIO
├── 扫查：scan_motor ─┐
├── 升降：lift_motor ─┴→ rs485_bus → USART3 + PB14 DE
└── 舵机：servo_control → timer_accessories + TIM1辅助入口 → PE13/PE9

设备反馈：CAN/UART中断 → HAL回调 → 驱动缓存 → Robot反馈 → B5组包 → USART1
```

此图表示职责关系，不表示所有调用都串行发生：TIM3在中断里推进底盘发送，
RS485动作由Robot_Task异步推进；中断负责事件与接收，主循环完成主要协议和状态机处理。
停止路径也经过队列和驱动专用处理，具体优先级见第16节。

阅读顺序建议为 `robot_boot_config.h` → `main.c` → `robot.h/.c` → 对应模块驱动 → 外设初始化。
修改接线要同步Core和 `vehicle_config.c`；修改线上协议要同步协议层、桥接层、Humble通信库与测试；
新增业务源文件要加入顶层CMake。新增附件的正常调用从Robot进入，保持控制权、反馈和停止契约一致。


## 19. DETA40-A IMU纯解析层（未接入硬件）

源码为 `User/drivers/imu/imu_can.c/.h`；初始化BSP为 `User/bsp/bsp_imu_can.c/.h`。
解析及软件初始化、FDCAN2配置/启停、中断取帧/队列均已实现；BSP编入固件并连接向量/回调，
但不在main初始化或消费，通知/NVIC仍关闭，不发问答请求，无方向闭环或ROS上传。
当前固件链接18个User源文件；纯解析器仍只由主机测试链接，尚未在主循环调用。

### 函数与报文

- `ImuCan_Init()`：清除软件对象的反馈、有效标志、时间和计数；不操作硬件。
- `ImuCan_DecodeFrame()`：校验标准经典数据帧、ID与精确长度，成功才提交对应数据。
- `ImuCan_GetFeedback()`：复制缓存；成功只表示复制成功，不表示收齐/新鲜/设备健康。
- `ImuCan_IsFresh()`：按掩码逐项检查“收到过且本地接收时间未超时”，不判断设备采样冻结。
- `ImuCan_GetDiagnostics()`：读取更新/忽略/错误计数，不重置、不打印、不上传。

| CAN ID（十六进制） | 字节数 | 数据项 | 换算或保留约定 |
|---|---:|---|---|
| 0x305 | 8 | 四元数 | int16 / 32767，保持Q0..Q3顺序与符号，不归一化 |
| 0x306 | 6 | roll/pitch/yaw | int16 × 0.0001 rad |
| 0x290 | 6 | X/Y/Z角速度 | int16 × 0.001 rad/s |
| 0x289 | 6 | X/Y/Z加速度 | int16 × 0.01 m/s²，不自动扣重力 |
| 0x304 | 4 | 姿态时间 | 原始32位位模式，不自动扩展/与其他帧配时 |
| 0x288 | 8 | IMU时间、状态、温度 | 前两项保留原始值；温度int16 × 0.01 ℃ |
| 0x307 | 6 | 姿态精度 | int16 × 0.0001 rad，不是加速度，不生成协方差 |
| 0x256 | 8 | 设备状态 | 时间、GENERAL、CLOCK原始值，不猜状态位 |

所有多字节字段按小端逐字节读取，不依赖结构体强转、CPU对齐或主机端序。
未知但合法的标准帧返回IGNORED；类型非法、长度不符和畸形四元数返回BAD_FRAME，
不会覆盖任何已有反馈或刷新有效时间；诊断计数会正常累计。
四元数模平方检查范围[0.99,1.01]是工程容差，不是厂家精度或设备健康指标。
时间、状态等未知语义不参与就绪判定，姿态精度的负值/哨兵含义也不擅自解释。

### 对象、并发和验证边界

使用前调用 `ImuCan_Init(&imu)` 或全零初始化，例如 `ImuCan imu = {0};`；这不启动硬件。
全零四元数不是有效姿态，必须看各项meta.received；各项分别保存接收时间和更新次数。
max_age_ms要求小于2^31，边界年龄等于阈值时仍算新鲜；支持正常毫秒tick回绕，
但不能跨完整32位周期后继续信任旧缓存。不同报文默认不严格采样同步。
本实现要求同一执行上下文访问；若未来ISR收包，先入队再由单一任务解析/读取。
目前没有跨中断原子快照或跨任务锁，不能只加volatile就共享对象。

无硬件测试已加入 `bash tests/run_host_tests.sh`，覆盖8类报文、2,048种长度输入、
大小端/符号/单位、无效帧不覆盖、新鲜度边界、tick与计数回绕、多实例和20,000帧随机输入。
这不是实帧验证。下一步接主循环出队/解析，再显式启用通知/NVIC，台架核对实际CAN帧、
四元数方向、设备时间和安装轴向；当前没有电机控制或ROS反馈接口变更。

协议依据：[厂家标准CAN字段表](https://doc.fdisystems.cn/developers/02-fdilink/FDI_Standard_Can_Link.html)、
[厂家字节序说明](https://doc.fdisystems.cn/developers/02-fdilink/02-data-types.html)。
当前官网下载CAN SDK仍为0xFC…0xFD分包例程，不含本标准报文解析器；此实现按官方字段表适配，
不冒称直接调用了匹配SDK。0x288时间/状态的Factor待厂家或实帧确认，因此保留原始值。


### FDCAN2初始化/启停接口（代码已写入，未在启动流程调用）

- `BspImuCan_Init()`：核对共享时钟、CAN1状态和实际RAM范围后，配置PB5 RX/PB6 TX（AF9）、经典CAN 1Mbps、8个ID白名单和32项RX FIFO0。只配置不启动；运行中重复Init拒绝，停止且配置完成时重复Init不清缓存。
- `BspImuCan_Start()`：显式启动本路控制器；不发送应用命令。当前中断/队列已连接，主循环消费尚未接入，通知/NVIC保持关闭，不能把Start成功当成已能持续接收并更新IMU反馈。
- `BspImuCan_Stop()`：关闭本路通知/NVIC并停止CAN2，不关闭共享时钟、不停CAN1、不清软件反馈；任一步失败均返回false。

当前实现前提：CAN1已完成最终初始化，共享FDCAN时钟已开启、核时钟80MHz、CCU无额外分频。
1Mbps计算为80MHz/(1×(1+59+20))，采样点75%；不满足时拒绝配置，不改PLL/RCC或电机波特率。
CAN2的RAM为[512,648)个32位字（从SRAMCAN_BASE起算），当前CAN1为[0,200)字；
代码按CAN1实际msgRam范围检查重叠。FIFO仅32项，未取帧时会填满并丢新帧；本阶段Start仅供后续分步启停验证。
接收IRQ优先级预设3，低于当前CAN1的0；本轮已增加ISR入口，但没有EnableIRQ/ActivateNotification调用。
没有TX缓冲，不提供应用发送；普通CAN模式的硬件ACK不等于主动发送查询。
PB5/PB6必须通过实际板级收发器接IMU CAN_H/CAN_L；不臆造收发器STB/EN引脚或改公共电源。

失败清理只操作本路HAL句柄和PB5/PB6；清理为尽力而为，错误返回不得当作硬件验收或故障已恢复。
MSP未修改；唯一HAL回调增加CAN2分支，CAN1原分支保留。旧CAN1的MSP DeInit会关闭共享时钟，
后续若要重配CAN1，必须先停CAN2并单独核对恢复顺序，不能声称可任意热重配。
BSP因ISR/回调引用已加入User/CMakeLists.txt，但main没有调用，通知/NVIC未启用；纯解析器仍排除。
主机测试验证的是配置与调用顺序，不替代实机波特率、接线、终端电阻、FIFO和停止响应验收。


### CAN2接收中断与原始队列（已写入，未自动启用）

链路：FDCAN2_IT0/IT1_IRQHandler → BspImuCan_IrqHandler → HAL_FDCAN_IRQHandler →
唯一HAL_FDCAN_RxFifo0Callback的CAN2分支 → BspImuCan_OnRxFifo0 → 64帧原始队列。
CAN2句柄仍在BSP私有；CAN1接收分支保持原调用。优先级仍为3，未开放NVIC/通知。

ISR每次最多取32帧；HAL取帧使用64B临时区，校验标准/经典/数据帧、ID范围、DLC后，
只复制最多8B到ImuCan_Frame，不猜HAL DLC编码。各ID精确长度和数值含义留给主循环解析。
每帧携带HAL_GetTick本机取帧时间，不是IMU采样或硬件到达时间。队列满时丢新帧并继续排空硬件FIFO。
达到预算仍非空则软件置pending；下一次即使没有新消息标志，也会补取FIFO，不必等待下一帧。

队列64槽全部可用，head/tail为uint32自然回绕计数。入队、Pop和诊断快照使用保存/恢复PRIMASK的短临界区，
不是只给索引加volatile；先前关闭的中断不会因退出临界区被误开启。只允许单一主循环消费者。
中断里不调用解析器，不打印/延时，不做HAL Stop/DeInit或电机控制。

HAL取帧失败、bus-off、通用HAL错误会锁存faulted并屏蔽本路通知/NVIC，不修改CCCR自动恢复。
CAN1保留原bus-off恢复行为，CAN2在共享回调中提前返回，不进入旧恢复逻辑。
warning/passive等状态先记录，bus-off才锁存；停止和通知关闭失败均如实返回/统计。
faulted后Start拒绝，需先Stop，再显式Init清除队列/统计/锁存；Stop本身不清旧队列或刷新时间。
硬件FIFO满/丢帧记录的是事件次数，标志可能合并，不能冒称精确丢失帧数。

BspImuCan_PopFrame和GetRxDiagnostics已提供供测试和后续主循环使用，但本轮不在main调用，
不更新ImuCan_Feedback。故障/停止后仍可出队旧帧，调用者须结合故障和原时间判定，不能当新鲜姿态使用。
Start仍不开放接收：下步接消费者及启动/重启时的残留帧处理，再显式启用通知/NVIC；本轮未烧录/未完成实帧验证。
