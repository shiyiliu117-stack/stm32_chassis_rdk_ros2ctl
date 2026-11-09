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
        for name in ('FDCAN2_IT0_IRQHandler','FDCAN2_IT1_IRQHandler'):
            self.assertEqual(function(source,name).strip(),'BspImuCan_IrqHandler();')
            self.assertIn(name+'(void)',header)
        self.assertIn('HAL_FDCAN_IRQHandler(&hfdcan1)',function(source,'FDCAN1_IT0_IRQHandler'))

    def test_one_shared_receive_callback_preserves_can1_branch(self):
        source=code('User/bsp/bsp_fdcan.c')
        body=function(source,'HAL_FDCAN_RxFifo0Callback')
        self.assertRegex(body,r'if\s*\(hfdcan\s*==\s*&hfdcan1\)\s*\{\s*fdcan1_rx_callback\(\);\s*\}')
        self.assertIn('hfdcan->Instance == FDCAN2',body)
        self.assertIn('BspImuCan_OnRxFifo0(RxFifo0ITs)',body)
        self.assertLess(body.index('fdcan1_rx_callback'),body.index('BspImuCan_OnRxFifo0'))
        for name in ('HAL_FDCAN_RxFifo0Callback','HAL_FDCAN_ErrorStatusCallback','HAL_FDCAN_ErrorCallback'):
            definitions=[]
            for path in (ROOT/'User').rglob('*.c'):
                definitions+=re.findall(r'\bvoid\s+'+name+r'\s*\([^;{}]*\)\s*\{',code(path))
            self.assertEqual(len(definitions),1,name)

    def test_can2_errors_return_before_legacy_auto_recovery(self):
        source=code('User/bsp/bsp_fdcan.c')
        body=function(source,'HAL_FDCAN_ErrorStatusCallback')
        self.assertRegex(body,r'if\s*\(hfdcan->Instance == FDCAN2\)\s*\{\s*BspImuCan_OnErrorStatus\(ErrorStatusITs\);\s*return;\s*\}')
        self.assertLess(body.index('BspImuCan_OnErrorStatus'),body.index('CLEAR_BIT'))
        self.assertIn('CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT)',body)
        self.assertIn('BspImuCan_OnError(HAL_FDCAN_GetError(hfdcan))',function(source,'HAL_FDCAN_ErrorCallback'))

    def test_no_automatic_enable_or_isr_parsing(self):
        source=code('User/bsp/bsp_imu_can.c')
        self.assertNotRegex(source,r'\b(?:HAL_NVIC_EnableIRQ|HAL_FDCAN_ActivateNotification|ImuCan_DecodeFrame)\s*\(')
        self.assertNotRegex(code('Core/Src/main.c'),r'\b(?:BspImuCan_\w+|ImuCan_Init)\s*\(')
        self.assertNotIn('HAL_FDCAN_Stop',function(source,'latch_rx_fault'))
        self.assertNotIn('HAL_FDCAN_DeInit',function(source,'latch_rx_fault'))

if __name__=='__main__': unittest.main()
