/**
 * @file test_vehicle_config.c
 * @brief 无硬件配置测试，同时检查 Robot 契约头文件能被 C 编译器使用。
 *
 * 用法见 README 的“主机测试”；只链接 vehicle_config.c，不调用尚未实现的 Robot_*。
 * 每组从只读默认配置复制出 c，只修改一个条件，检查能否得到预期错误。
 * 测试依赖 assert，不能用 -DNDEBUG 编译，否则断言会被移除。
 */
#include "app/robot.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define MOD(name) VEHICLE_MODULE_BIT(VEHICLE_MODULE_##name)

/**
 * 穷举两种底盘各64种附件组合，不按车型限制附件使用。
 * ALL 仅模拟未来驱动具备，配置通过不表示当前固件已能驱动这些附件。
 */
static void test_module_combinations(void)
{
    const VehicleModule options[] = {VEHICLE_MODULE_PROBE, VEHICLE_MODULE_RS485,
        VEHICLE_MODULE_SCAN, VEHICLE_MODULE_AUX_AXES, VEHICLE_MODULE_PULSE,
        VEHICLE_MODULE_SERVO};
    for (unsigned p = 0; p < VEHICLE_PROFILE_COUNT; ++p) {
        for (unsigned combination = 0; combination < 64U; ++combination) {
            VehicleConfig c = *VehicleConfig_Get((VehicleProfile)p);
            VehicleModuleMask enabled = VEHICLE_MODULES_CORE;
            VehicleModuleMask original = c.modules;
            VehicleModuleMask original_required = c.required_modules;
            bool original_review = c.review_required;
            VehicleChassisModel original_model = c.chassis.model;
            for (unsigned i = 0; i < 6U; ++i) {
                if ((combination & (1U << i)) != 0U)
                    enabled |= VEHICLE_MODULE_BIT(options[i]);
            }
            c.scan_node_id = 1U;
            c.ydmt_node_id[0] = 2U;
            c.ydmt_node_id[1] = 3U;
            VehicleConfigResult result = VehicleConfig_SetModules(&c, enabled, enabled);
            if ((enabled & MOD(SCAN)) != 0U &&
                (enabled & MOD(RS485)) == 0U) {
                assert(result == VEHICLE_CONFIG_MISSING_DEPENDENCY);
            } else if ((enabled & (MOD(PULSE) | MOD(SERVO))) == (MOD(PULSE) | MOD(SERVO))) {
                assert(result == VEHICLE_CONFIG_RESOURCE_CONFLICT);
            } else {
                assert(result == VEHICLE_CONFIG_OK);
                assert(c.modules == enabled && c.required_modules == enabled);
                assert(c.review_required == (original != enabled || original_required != enabled));
                c.review_required = false; /* 仅模拟确认过新的实际装配。 */
                assert(VehicleConfig_CheckBoot(&c, VEHICLE_MODULES_ALL) == VEHICLE_CONFIG_OK);
            }
            if (result != VEHICLE_CONFIG_OK) {
                assert(c.modules == original && c.required_modules == original_required);
                assert(c.review_required == original_review);
            }
            assert(c.chassis.model == original_model);
        }
    }
}

/** @return 全部断言通过返回0；失败时 assert 终止进程，便于脚本发现回归。 */
int main(void)
{
    const VehicleConfig *tracked = VehicleConfig_Get(VEHICLE_PROFILE_RDK_TRACKED);
    const VehicleConfig *four = VehicleConfig_Get(VEHICLE_PROFILE_DUCT_FOUR_WHEEL);
    VehicleConfig c;
    /* 1. 默认配置可取；负数、COUNT 和空指针不能越过查询/校验边界。 */
    assert(tracked != NULL && four != NULL);
    assert(VehicleConfig_Get((VehicleProfile)-1) == NULL);
    assert(VehicleConfig_Get(VEHICLE_PROFILE_COUNT) == NULL);
    assert(VehicleConfig_GetModuleHardware((VehicleModule)-1) == NULL);
    assert(VehicleConfig_GetModuleHardware(VEHICLE_MODULE_COUNT) == NULL);
    assert(VehicleConfig_Validate(NULL) == VEHICLE_CONFIG_INVALID_ARGUMENT);
    /* 2. 每个模块有资源说明，两种配置都通过静态一致性检查。 */
    for (unsigned i = 0; i < VEHICLE_MODULE_COUNT; ++i)
        assert(VehicleConfig_GetModuleHardware((VehicleModule)i)->wiring != NULL);
    for (unsigned i = 0; i < VEHICLE_PROFILE_COUNT; ++i)
        assert(VehicleConfig_Validate(VehicleConfig_Get((VehicleProfile)i)) == VEHICLE_CONFIG_OK);
    /* 3. 区分“组合已确认”和“驱动已实现”：当前只有履带配置满足编译能力。 */
    assert(VehicleConfig_CheckBoot(tracked, VEHICLE_MODULES_RDK_CURRENT) == VEHICLE_CONFIG_OK);
    assert(VehicleConfig_CheckBoot(four, VEHICLE_MODULES_RDK_CURRENT) == VEHICLE_CONFIG_DRIVER_MISSING);
    assert((tracked->modules & MOD(SERVO)) == 0U);
    assert((four->modules & (MOD(PROBE) | MOD(SERVO))) == 0U);
    assert((four->modules & (MOD(SCAN) | MOD(AUX_AXES))) ==
           (MOD(SCAN) | MOD(AUX_AXES)));
    assert((four->modules & MOD(PULSE)) == 0U);
    assert((VEHICLE_MODULES_COMPILED & MOD(PULSE)) == 0U);
    /* 4. 固定槽位与机械参数回归，防止把编码器换算与上位机重复补偿。 */
    assert(tracked->chassis.active_motor_mask == 0x0A);
    assert(four->chassis.active_motor_mask == 0x0F);
    assert(fabsf(four->chassis.track_width_m - 0.3014f) < 0.000001f);
    assert(fabsf(tracked->chassis.driver_gear_ratio /
                 tracked->chassis.physical_gear_ratio - 0.384064f) < 0.000001f);
    /* 5. 舵机改用 TIM1；可与 TB6612 共存，但不能与虚拟轴共存。 */
    c = *tracked;
    c.modules |= MOD(SERVO);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_OK);
    c.modules |= MOD(PULSE);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_RESOURCE_CONFLICT);
    /* 6. DMTP 不能脱离 RS485 服务单独启用。 */
    c = *tracked;
    c.modules |= MOD(SCAN);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_MISSING_DEPENDENCY);
    /* 7. 人工确认、编译能力是两道独立门禁；ALL 仅模拟未来全部驱动完成。 */
    c = *four;
    c.review_required = true;
    assert(VehicleConfig_CheckBoot(&c, VEHICLE_MODULES_ALL) == VEHICLE_CONFIG_REVIEW_REQUIRED);
    c.review_required = false; /* 模拟人工确认，不代表真正接通驱动 */
    assert(VehicleConfig_CheckBoot(&c, VEHICLE_MODULES_RDK_CURRENT) == VEHICLE_CONFIG_DRIVER_MISSING);
    assert(VehicleConfig_CheckBoot(&c, VEHICLE_MODULES_ALL) == VEHICLE_CONFIG_OK);
    /* 8. 同一总线站号必须唯一；禁止广播0和超出工程范围的地址。 */
    c.ydmt_node_id[0] = c.ydmt_node_id[1];
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_ADDRESS);
    c.ydmt_node_id[0] = 2;
    c.scan_node_id = 0;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_ADDRESS);
    c.scan_node_id = 248;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_ADDRESS);
    c = *four;
    c.review_required = false;
    c.ydmt_node_id[0] = c.scan_node_id;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_OK);
    assert(VehicleConfig_CheckBoot(&c, VEHICLE_MODULES_COMPILED) == VEHICLE_CONFIG_OK);
    /* 9. 必需执行轴的总线也必须是必需项，不能因依赖未就绪而“降级激活”。 */
    c = *four;
    c.required_modules &= ~MOD(RS485);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_MISSING_DEPENDENCY);
    /* 10. 模板来源不是构型限制；替换一整份自洽的底盘参数不受旧模板约束。 */
    c = *tracked;
    c.chassis = four->chassis;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_OK);
    /* 11. 检查未知模块位、required 非子集，以及核心服务被标为非必需。 */
    c = *tracked;
    c.modules |= UINT32_C(1) << 31;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_MODULES);
    c = *tracked;
    c.required_modules |= MOD(SCAN);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_MODULES);
    c = *tracked;
    c.required_modules &= ~MOD(REMOTE);
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_MODULES);
    /* 12. 机械数据非法时不能继续：NaN、负几何、零减速比、槽位/方向/ID 错配。 */
    c = *tracked;
    c.chassis.wheel_radius_m = NAN;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    c = *tracked;
    c.chassis.track_width_m = -1;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    c = *tracked;
    c.chassis.physical_gear_ratio = 0;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    c = *tracked;
    c.chassis.active_motor_mask = 0x0F;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    c = *tracked;
    c.chassis.motor_direction[1] = 0;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    c = *tracked;
    c.chassis.motor_can_id[1] = 3;
    assert(VehicleConfig_Validate(&c) == VEHICLE_CONFIG_INVALID_CHASSIS);
    /* 13. 编译能力位图也必须合法；UINT32_MAX 不能用来跳过缺失驱动检查。 */
    assert(VehicleConfig_CheckBoot(tracked, UINT32_MAX) == VEHICLE_CONFIG_INVALID_MODULES);
    /* 14. 模块查询不等于具备驱动；空对象/越界编号安全返回 false。 */
    assert(VehicleConfig_HasModule(tracked, VEHICLE_MODULE_PROBE));
    assert(!VehicleConfig_HasModule(tracked, VEHICLE_MODULE_SCAN));
    assert(VehicleConfig_HasModule(four, VEHICLE_MODULE_SCAN));
    assert(!VehicleConfig_HasModule(NULL, VEHICLE_MODULE_SCAN));
    assert(!VehicleConfig_HasModule(tracked, (VehicleModule)-1));
    assert(!VehicleConfig_HasModule(tracked, VEHICLE_MODULE_COUNT));
    assert(VehicleConfig_SetModules(NULL, 0, 0) == VEHICLE_CONFIG_INVALID_ARGUMENT);
    /* 15. 重复写入不清除已有待确认状态，防止绕过人工装配确认。 */
    c = *tracked;
    c.review_required = true;
    assert(VehicleConfig_SetModules(&c, c.modules, c.required_modules) == VEHICLE_CONFIG_OK);
    assert(c.review_required);
    test_module_combinations();
    assert(VehicleConfig_GetBoot(NULL) == VEHICLE_CONFIG_INVALID_ARGUMENT);
    assert(VehicleConfig_GetBoot(&c) == VEHICLE_CONFIG_OK);
    assert(c.chassis.wheel_radius_m == tracked->chassis.wheel_radius_m);
    assert(c.scan_node_id == 1U && c.ydmt_node_id[0] == 2U && c.ydmt_node_id[1] == 3U);
    puts("vehicle_config: all assertions passed (no hardware IO)");
    return 0;
}
