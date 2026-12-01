
#ifndef AGV_MOTION_H
#define AGV_MOTION_H

#include "main.h"
#include "line_sensor.h"
#include <stdint.h>

typedef enum
{
    AGV_MOTION_IDLE = 0,
    AGV_MOTION_RUNNING,
    AGV_MOTION_ARRIVED,     /* den dich bang dem xung hoac gap vach tai hang */
    AGV_MOTION_WAIT_LINE    /* giu phanh va cho thay lai line */
} AGV_MotionState_t;

typedef struct
{
    float   target_mm;          /* moc dich danh nghia tinh tu luc Start */
    float   cruise_mm_s;

    uint8_t line_follow;        /* 1: bam line, 0: chay thang */

    uint8_t use_cruise_profile; /* dung moc target de giam toc */
    uint8_t stop_on_load_marker;

    /* Thong so tiep can dich khi dung theo cam bien */
    float   slow_dist_mm;       /* cham truoc target mot doan */
    float   slow_speed_mm_s;
    LinePreference_t branch_at_fork;  /* NONE neu doan khong co nhanh */
} AGV_Segment_t;

void AGV_Motion_Init(void);

/* Goi tu main. Bat dau 1 doan duong, quang duong tinh tu 0 */
void AGV_Motion_Start(const AGV_Segment_t *segment);

/* Goi trong ngat TIM2 moi ROBOT_CONTROL_PERIOD_MS */
void AGV_Motion_Tick(void);

AGV_MotionState_t AGV_Motion_GetState(void);

/* Du lieu cho telemetry */
float AGV_Motion_GetDistance(void);     /* mm, tinh tu luc Start */
float AGV_Motion_GetSpeedRef(void);     /* mm/s */
float AGV_Motion_GetOmegaCmd(void);     /* rad/s */

#endif /* AGV_MOTION_H */
