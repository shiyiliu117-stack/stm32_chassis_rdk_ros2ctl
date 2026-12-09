#include "communication/ros2/imu_telemetry.h"
#include "communication/ros2/ros2_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(int argc,char **argv)
{
    bool emit=argc==2 && strcmp(argv[1],"--emit")==0;
    ImuCan_Feedback f={0}; ImuService_Diagnostics d={0};
    d.initialized=true; d.transport.initialized=true; d.transport.running=true;
    d.transport.generation=1U; d.transport.received_frames=100U;
    f.quaternion[0]=1.0f; f.gyro_rad_s[0]=1.0f; f.gyro_rad_s[1]=-2.0f;
    f.acceleration_m_s2[2]=9.81f; f.temperature_c=25.5f;
    f.imu_timestamp_raw=UINT32_MAX; f.imu_status_raw=0xAABB;
    uint8_t frame[ROS2_IMU_STATUS_LENGTH],before[ROS2_IMU_STATUS_LENGTH];
    memset(frame,0xA5,sizeof(frame)); memcpy(before,frame,sizeof(frame));
    assert(!ImuTelemetry_Data(frame,0U,IMU_CAN_DATA_GYRO,200U,&f,&d));
    assert(memcmp(frame,before,sizeof(frame))==0);
    assert(!ImuTelemetry_Data(frame,0U,(ImuCan_DataItem)8,200U,&f,&d));
    assert(!ImuTelemetry_Data(NULL,0U,IMU_CAN_DATA_GYRO,200U,&f,&d));
    assert(ImuTelemetry_Status(frame,0U,200U,&f,&d));
    assert(Ros2Protocol_ReadU32(frame+16)==0U && frame[5]==7U); /* 未收到≠有效零姿态。 */
    for (unsigned i=0U;i<IMU_CAN_DATA_COUNT;++i) {
        f.meta[i].received=true; f.meta[i].received_ms=100U+i; f.meta[i].update_count=i+1U;
        assert(ImuTelemetry_Data(frame,(uint8_t)i,(ImuCan_DataItem)i,200U,&f,&d));
        assert(frame[2]==0x68U && frame[4]==1U && frame[5]==i && frame[6]==7U && frame[7]==0U);
        assert(Ros2Protocol_ReadU32(frame+16)==100U+i && Ros2Protocol_ReadU32(frame+20)==i+1U);
        assert(Ros2Protocol_ReadU16(frame+40)==Ros2Protocol_Crc16(frame,40U));
        if (emit) assert(fwrite(frame,1,ROS2_IMU_DATA_LENGTH,stdout)==ROS2_IMU_DATA_LENGTH);
    }
    assert(ImuTelemetry_Status(frame,8U,200U,&f,&d));
    assert(Ros2Protocol_ReadU32(frame+16)==255U && Ros2Protocol_ReadU32(frame+20)==100U);
    assert(Ros2Protocol_ReadU16(frame+44)==Ros2Protocol_Crc16(frame,44U));
    if (emit) assert(fwrite(frame,1,ROS2_IMU_STATUS_LENGTH,stdout)==ROS2_IMU_STATUS_LENGTH);
    /* UART积压300ms不能把旧样本伪装成新鲜；发送前刷新快照，源时间保持100。 */
    assert(ImuTelemetry_Data(frame,0U,IMU_CAN_DATA_QUATERNION,200U,&f,&d));
    assert(ImuTelemetry_PrepareTx(frame,ROS2_IMU_DATA_LENGTH,500U,&d));
    assert(Ros2Protocol_ReadU32(frame+12)==500U && Ros2Protocol_ReadU32(frame+16)==100U);
    assert(Ros2Protocol_ReadU16(frame+40)==Ros2Protocol_Crc16(frame,40U));
    ++d.transport.generation;
    assert(!ImuTelemetry_PrepareTx(frame,ROS2_IMU_DATA_LENGTH,501U,&d));
    d.transport.faulted=true; d.rx_fault_latched=true;
    assert(ImuTelemetry_Flags(&d)==31U);
    if (!emit) puts("IMU telemetry: layout, CRC, original time, all items, no-sample and fault flags PASS");
    return 0;
}
