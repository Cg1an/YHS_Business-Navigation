#ifndef __YHS_CAN_CONTROL__CAN_ID_H__
#define __YHS_CAN_CONTROL__CAN_ID_H__

#include <linux/can.h>


/* -------------------------- FW Tx -------------------------- */
#define FW_CTRL_CMD_ID                (0x18C4D1D0 | CAN_EFF_FLAG)
#define FW_STEERING_CTRL_CMD_ID       (0x18C4D2D0 | CAN_EFF_FLAG)
#define FW_IO_CMD_ID                  (0x18C4D7D0 | CAN_EFF_FLAG)
#define FW_MOTOR_CMD_ID               (0x18C4D8D0 | CAN_EFF_FLAG)

/* -------------------------- FW Rx -------------------------- */
#define FW_CTRL_FB_ID                 (0x18C4D1EF | CAN_EFF_FLAG)
#define FW_STEERING_CTRL_FB_ID        (0x18C4D2EF | CAN_EFF_FLAG)
#define FW_WHEEL_LF_PULSE_FB_ID       (0x18C4D6EF | CAN_EFF_FLAG)
#define FW_WHEEL_LR_PULSE_FB_ID       (0x18C4D7EF | CAN_EFF_FLAG)
#define FW_WHEEL_RR_PULSE_FB_ID       (0x18C4D8EF | CAN_EFF_FLAG)
#define FW_WHEEL_RF_PULSE_FB_ID       (0x18C4D9EF | CAN_EFF_FLAG)
#define FW_IO_FB_ID                   (0x18C4DAEF | CAN_EFF_FLAG)
#define FW_MOTOR_FB_ID                (0x18C4DBEF | CAN_EFF_FLAG)
#define FW_FRONT_ANGLE_FB_ID          (0x18C4DCEF | CAN_EFF_FLAG)
#define FW_REAR_ANGLE_FB_ID           (0x18C4DDEF | CAN_EFF_FLAG)
#define FW_BMS_FB_ID                  (0x18C4E1EF | CAN_EFF_FLAG)
#define FW_BMS_FLAG_FB_ID             (0x18C4E2EF | CAN_EFF_FLAG)
#define FW_DRIVE_MOTOR_CUR_FB_ID      (0x18C4E3EF | CAN_EFF_FLAG)
#define FW_STEERING_MOTOR_CUR_FB_ID   (0x18C4E4EF | CAN_EFF_FLAG)


/* -------------------------- FR Tx -------------------------- */
#define FR_REMOTE_TORQUE_CTRL_CMD_ID  (0x18C4D0D0 | CAN_EFF_FLAG)
#define FR_AUTO_TORQUE_CTRL_CMD_ID    (0x18C4D1D0 | CAN_EFF_FLAG)
#define FR_CTRL_CMD_ID                (0x18C4D2D0 | CAN_EFF_FLAG)
#define FR_IO_CMD_ID                  (0x18C4D7D0 | CAN_EFF_FLAG)

/* -------------------------- FR Rx -------------------------- */
#define FR_CTRL_FB_ID                 (0x18C4D2EF | CAN_EFF_FLAG)
#define FR_WHEEL_LR_FB_ID             (0x18C4D7EF | CAN_EFF_FLAG)
#define FR_WHEEL_RR_FB_ID             (0x18C4D8EF | CAN_EFF_FLAG)
#define FR_IO_FB_ID                   (0x18C4DAEF | CAN_EFF_FLAG)
#define FR_DRIVE_MCU_FB_ID            (0x18C4DCEF | CAN_EFF_FLAG)
#define FR_ODO_FB_ID                  (0x18C4DEEF | CAN_EFF_FLAG)
#define FR_BMS_INFO_FB_ID             (0x18C4E1EF | CAN_EFF_FLAG)
#define FR_BMS_FLAG_INFO_FB_ID        (0x18C4E2EF | CAN_EFF_FLAG)
#define FR_VEH_DIAG_FB_ID             (0x18C4EAEF | CAN_EFF_FLAG)
#define FR_EBOX_STATE_FB_ID1          (0x18FFFFFB | CAN_EFF_FLAG)
#define FR_EBOX_STATE_FB_ID2          (0x18FFFFFC | CAN_EFF_FLAG)
#define FR_EBOX_STATE_FB_ID3          (0x18FFFFFD | CAN_EFF_FLAG)


/* -------------------------- DT Tx -------------------------- */
#define DT_CTRL_CMD_ID                (0x18C4D1D0 | CAN_EFF_FLAG)
#define DT_IO_CMD_ID                  (0x18C4D7D0 | CAN_EFF_FLAG)

/* -------------------------- DT Rx -------------------------- */
#define DT_CTRL_FB_ID                 (0x18C4D1EF | CAN_EFF_FLAG)
#define DT_IO_FB_ID                   (0x18C4DAEF | CAN_EFF_FLAG)
#define DT_BMS_FB_ID                  (0x18C4E1EF | CAN_EFF_FLAG)
#define DT_BMS_FLAG_FB_ID             (0x18C4E2EF | CAN_EFF_FLAG)


/* -------------------------- MK Tx -------------------------- */
#define MK_CTRL_CMD_ID                (0x18C4D2D0 | CAN_EFF_FLAG)
#define MK_IO_CMD_ID                  (0x18C4D7D0 | CAN_EFF_FLAG)

/* -------------------------- MK Rx -------------------------- */
#define MK_CTRL_FB_ID                 (0x18C4D2EF | CAN_EFF_FLAG)
#define MK_IO_FB_ID                   (0x18C4DAEF | CAN_EFF_FLAG)
#define MK_BMS_INFO_FB_ID             (0x18C4E1EF | CAN_EFF_FLAG)
#define MK_BMS_FLAG_INFO_FB_ID        (0x18C4E2EF | CAN_EFF_FLAG)
#define MK_VEH_DIAG_FB_ID             (0x18C4EAEF | CAN_EFF_FLAG)


/* ----------------------- Ultrasonic ------------------------ */
#define ULTRASONIC_FB_ID1             (0x18C4E8EF | CAN_EFF_FLAG)
#define ULTRASONIC_FB_ID2             (0x18C4E9EF | CAN_EFF_FLAG)

#endif