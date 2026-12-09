#!/usr/bin/env python3
"""真实中断/共享回调的接线检查；运行时行为由真实BSP+HAL替身测试覆盖。"""
from pathlib import Path
import re
import unittest

ROOT=Path(__file__).resolve().parents[1]
def code(path):
    text=(ROOT/path).read_text(encoding='utf-8')
    return re.sub(r'/\*.*?\*/|//[^\n]*','',text,flags=re.S)
def function(source,name):
    match=re.search(r'\b'+re.escape(name)+r'\s*\([^;{}]*\)\s*\{',source)
    if not match: raise AssertionError('Missing function '+name)
    start=match.end(); depth=1
    for i in range(start,len(source)):
        if source[i]=='{': depth+=1
        elif source[i]=='}':
            depth-=1
            if depth==0: return source[start:i]
    raise AssertionError('Unclosed function '+name)

class ImuRxWiring(unittest.TestCase):
    def test_vector_wrappers_use_private_bsp_handle(self):
        source=code('Core/Src/stm32h7xx_it.c')
        header=code('Core/Inc/stm32h7xx_it.h')
        for name in ('FDCAN3_IT0_IRQHandler','FDCAN3_IT1_IRQHandler'):
            self.assertEqual(function(source,name).strip(),'BspImuCan_IrqHandler();')
            self.assertIn(name+'(void)',header)
        self.assertIn('HAL_FDCAN_IRQHandler(&hfdcan1)',function(source,'FDCAN1_IT0_IRQHandler'))

    def test_one_shared_receive_callback_preserves_can1_branch(self):
        source=code('User/bsp/bsp_fdcan.c')
        body=function(source,'HAL_FDCAN_RxFifo0Callback')
        self.assertRegex(body,r'if\s*\(hfdcan\s*==\s*&hfdcan1\)\s*\{\s*fdcan1_rx_callback\(\);\s*\}')
        self.assertIn('hfdcan->Instance == FDCAN3',body)
        self.assertIn('BspImuCan_OnRxFifo0(RxFifo0ITs)',body)
        self.assertLess(body.index('fdcan1_rx_callback'),body.index('BspImuCan_OnRxFifo0'))
        for name in ('HAL_FDCAN_RxFifo0Callback','HAL_FDCAN_ErrorStatusCallback','HAL_FDCAN_ErrorCallback'):
            definitions=[]
            for path in (ROOT/'User').rglob('*.c'):
                definitions+=re.findall(r'\bvoid\s+'+name+r'\s*\([^;{}]*\)\s*\{',code(path))
            self.assertEqual(len(definitions),1,name)

    def test_can3_errors_return_before_legacy_auto_recovery(self):
        source=code('User/bsp/bsp_fdcan.c')
        body=function(source,'HAL_FDCAN_ErrorStatusCallback')
        self.assertRegex(body,r'if\s*\(hfdcan->Instance == FDCAN3\)\s*\{\s*BspImuCan_OnErrorStatus\(ErrorStatusITs\);\s*return;\s*\}')
        self.assertLess(body.index('BspImuCan_OnErrorStatus'),body.index('CLEAR_BIT'))
        self.assertIn('CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT)',body)
        self.assertIn('BspImuCan_OnError(HAL_FDCAN_GetError(hfdcan))',function(source,'HAL_FDCAN_ErrorCallback'))

    def test_ordered_startup_and_no_isr_parsing(self):
        source=code('User/bsp/bsp_imu_can.c')
        self.assertNotRegex(source,r'\bImuCan_DecodeFrame\s*\(')
        start=function(source,'BspImuCan_Start')
        self.assertLess(start.index('HAL_FDCAN_Start('),start.index('HAL_FDCAN_ActivateNotification('))
        self.assertLess(start.index('HAL_FDCAN_GetRxMessage('),start.index('HAL_FDCAN_ActivateNotification('))
        self.assertLess(start.index('rx_active = true'),start.index('HAL_NVIC_EnableIRQ('))
        self.assertIn('HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn)',start)
        self.assertNotIn('HAL_NVIC_EnableIRQ(FDCAN3_IT1_IRQn)',source)
        self.assertNotIn('HAL_FDCAN_Stop',function(source,'latch_rx_fault'))
        self.assertNotIn('HAL_FDCAN_DeInit',function(source,'latch_rx_fault'))

    def test_main_optional_start_does_not_require_sample_or_stop_chassis(self):
        main=function(code('Core/Src/main.c'),'main')
        self.assertLess(main.index('ImuService_Init();'),main.index('ImuService_Start();'))
        self.assertLess(main.index('Chassis_Motor_Init();'),main.index('ImuService_Start();'))
        self.assertLess(main.index('ImuService_Start();'),main.index('while (1)'))
        self.assertGreater(main.index('ImuService_ProcessRx();'),main.index('while (1)'))
        self.assertRegex(main,r'if\s*\(ROBOT_BOOT_IMU_ENABLED != 0U\)\s*\{\s*\(void\)ImuService_Start\(\);\s*\}')
        service=code('User/app/imu_service.c')
        startup=function(service,'ImuService_Start')
        self.assertNotRegex(startup,r'\b(?:HAL_Delay|Error_Handler|Motor_Stop|Robot_\w+)\s*\(')
        self.assertNotRegex(function(service,'ImuService_ProcessRx'),r'\bBspImuCan_(?:Start|Stop|Init)\s*\(')
        self.assertNotRegex(service,r'\bHAL_\w+\s*\(')

if __name__=='__main__': unittest.main()
