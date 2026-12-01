#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 电机前进为正；陀螺仪左转为正（保留编码器方向宏仅用于兼容未启用的 encoder.c 编译）。 */
#define MOTOR_LEFT_FORWARD_SIGN          1
#define MOTOR_RIGHT_FORWARD_SIGN         1
#define ENCODER_LEFT_SIGN                1
#define ENCODER_RIGHT_SIGN              -1
#define IMU_YAW_SIGN                     1.0f
#define MPU6050_ADDRESS                  0x68U
#define LINE_BLACK_LEVEL                 0U  /* 探头压黑时的 GPIO 电平：0=低，1=高。 */
#define BUZZER_ACTIVE_LEVEL              1U

/* 控制周期 10ms，电机 PWM 满量程 4000。 */
#define CONTROL_PERIOD_MS               10U
#define CONTROL_DT                      0.01f
#define MOTOR_PWM_LIMIT                 2800U
#define CAR_START_PWM                    800U  /* 起步基础 PWM */
#define CAR_START_RAMP_MS                800U  /* 起步升到直线基础 PWM 的时间 */
#define CAR_STRAIGHT_PWM                1000U
/* 直线底速补偿，每侧按基础 PWM 的百分比增减。右轮慢取正，左轮慢取负。 */
#ifndef CAR_STRAIGHT_TRIM_PERCENT
#define CAR_STRAIGHT_TRIM_PERCENT          0
#endif
#if CAR_STRAIGHT_TRIM_PERCENT < -20 || CAR_STRAIGHT_TRIM_PERCENT > 20
#error "CAR_STRAIGHT_TRIM_PERCENT must be an integer from -20 to 20"
#endif
#define CAR_ARC_PWM                     900U
#define CAR_TURN_PWM                     800U
#define CAR_ARC_FF_PWM                  200.0f /* 半圆曲率基础差速 PWM，按实车轮距微调 */
#define CAR_NORMAL_ARC_STEER_RATIO       0.65f /* 普通路线限制端线瞬态差速，避免单侧轮近停 */
#define CAR_CROSS_ARC_RECOVERY_SPEED_RATIO 0.80f /* M3/M4 偏离线中央或短时丢线时的前进 PWM 比例。 */

/* 直线与转弯：陀螺仪航向 PD；半圆循迹：8 路灰度位置 PD（输出均为左右轮差速 PWM）。 */
#define CAR_HEADING_KP                 1000.0f
#define CAR_HEADING_KD                   90.0f
#define CAR_LINE_KP                     500.0f
#define CAR_LINE_KD                     125.0f

/* 直线判点。先见白底，再确认终点黑线；M1 继续前移到轮轴压点，M2～M4 及时入弯。 */
#define CAR_STRAIGHT_MIN_MS             800U   /* 从进入直线段开始计时。见过全白且到此时间才开始认终点。 */
#define CAR_STRAIGHT_CONFIRM_MS          20U   /* 需要连续读到有效黑线的时间。10 ms 一拍，当前要两拍。 */
#define CAR_STRAIGHT_MAX_MS            9000U   /* 直线整段限时，包含确认黑线后的前移。到限时仍没到点就报 LINE 并停车。 */
#define CAR_STRAIGHT_HIT_COAST_MS       150U   /* M1 确认黑线后继续前移到轮轴压点的时间 */
#define CAR_STRAIGHT_TO_ARC_COAST_MS      0U   /* M2～M4 确认黑线后的入弯前移；0=下一拍入弯 */

/* 半圆判点与丢线保护。重新读到有效黑线时，清零出口和丢线计时。 */
#define CAR_ARC_EXIT_MIN_ANGLE_RAD      2.92f  /* 约 167° 后才接受从线中央驶入全白的出口。 */
#define CAR_ARC_CENTER_ERROR_MAX        1.0f   /* 黑线中心距探头阵列中心最多一格。 */
#define CAR_ARC_WHITE_EXIT_MS           150U   /* 合格的出口须连续全白这么久。 */
#define CAR_ARC_ARRIVAL_MARGIN_RAD     0.015f  /* 备用出口从 180° 前约 0.9° 开始接受居中黑线。 */
#define CAR_ARC_EXIT_OVERSHOOT_RAD     0.0873f /* 过 180° 约 5° 后，不再接受新的出口候选。 */
#define CAR_ARC_ARRIVAL_CONFIRM_MS       30U   /* 备用出口须在角窗内连续居中三拍。 */
#define CAR_ARC_MAX_MS                12000U   /* 单个半圆的总限时，含寻线和出口确认。 */
#define CAR_ARC_FIND_LINE_MS           1500U   /* 入弯还没找到黑线时，最多给多少找线时间。 */
#define CAR_ARC_LOST_LINE_MS            700U   /* 跟到过黑线后，累计丢线达到此值就报 LINE。 */

/* 交叉路线换段时对准车头。进入转向和结束转向使用各自的误差门槛。 */
#define CAR_TURN_ENTER_ERROR_RAD      0.035f  /* 目标航向误差大于此值，先转向。 */
#define CAR_TURN_DONE_ERROR_RAD       0.030f  /* 转向中误差收敛到此值，开始下一段。 */
#define CAR_TURN_TIMEOUT_MS            3000U   /* 单次转向用时超过此值，报 TIME。 */
#endif
