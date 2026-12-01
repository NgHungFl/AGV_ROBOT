
#include "agv_motion.h"
#include "robot_config.h"
#include "encoder.h"
#include "wheel_control.h"
#include "motion_profile.h"
#include "line_tracking.h"
#include <math.h>

/* ================= TRANG THAI ================= */

static volatile AGV_MotionState_t motion_state = AGV_MOTION_IDLE;

static AGV_Segment_t seg;

static float s_origin   = 0.0f;
static float s_now      = 0.0f;
static float v_ref      = 0.0f;
static float omega_cmd  = 0.0f;

static LinePreference_t pending_branch = LINE_PREF_NONE;
static uint8_t line_state_samples = 0;
static uint8_t load_marker_samples = 0;

/* ================= HAM NOI BO ================= */

static float Limit(float x, float lim)
{
    if (x > lim)
    {
        return lim;
    }

    if (x < -lim)
    {
        return -lim;
    }

    return x;
}

static uint8_t AGV_Motion_LoadMarkerDetected(const LineSensor_Data_t *line)
{
    const uint16_t threshold = AGV_LOAD_MARKER_BLACK_THRESHOLD;

    /* Dung gia tri chuan hoa tung mat, doc tu S1 (trai) den S5 (phai). */
    if ((line->value[0] >= threshold) ||
        (line->value[1] < threshold) ||
        (line->value[2] < threshold) ||
        (line->value[3] < threshold) ||
        (line->value[4] >= threshold))
    {
        load_marker_samples = 0U;
        return 0U;
    }

    load_marker_samples++;
    return (load_marker_samples >= AGV_LOAD_MARKER_CONFIRM_SAMPLES);
}

static uint8_t AGV_Motion_ForkDetected(const LineSensor_Data_t *line)
{
    return (line->value[2] < LINE_DETECT_THRESHOLD) &&
           (line->value[1] >= LINE_DETECT_THRESHOLD) &&
           (line->value[3] >= LINE_DETECT_THRESHOLD);
}

static void AGV_Motion_Stop(AGV_MotionState_t state)
{
    v_ref = 0.0f;
    omega_cmd = 0.0f;
    WheelControl_Hold();
    motion_state = state;
}

static uint8_t AGV_Motion_UpdateLineState(LineStatus_t line_status)
{
    if (motion_state == AGV_MOTION_WAIT_LINE)
    {
        if (line_status == LINE_LOST)
        {
            line_state_samples = 0U;
            return 0U;
        }

        if (++line_state_samples < AGV_LINE_RESUME_SAMPLES)
        {
            return 0U;
        }

        line_state_samples = 0U;
        motion_state = AGV_MOTION_RUNNING;
        return 1U;
    }

    if (line_status == LINE_DETECTED)
    {
        line_state_samples = 0U;
        return 1U;
    }

    if (++line_state_samples < AGV_LINE_PAUSE_SAMPLES)
    {
        return 1U;
    }

    line_state_samples = 0U;
    load_marker_samples = 0U;
    MotionProfile_ResetSpeed();
    LineTracking_Reset();
    AGV_Motion_Stop(AGV_MOTION_WAIT_LINE);
    return 0U;
}

/* ================= KHOI TAO ================= */

void AGV_Motion_Init(void)
{
    motion_state = AGV_MOTION_IDLE;

    LineTracking_Reset();
    WheelControl_Init();
}

void AGV_Motion_Start(const AGV_Segment_t *segment)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    seg = *segment;

    s_origin = Encoder_GetCenterDistance();

    LineSensor_SetPreference(LINE_PREF_NONE);
    LineTracking_Reset();

    if (seg.use_cruise_profile)
    {
        MotionProfile_StartCruise(seg.cruise_mm_s);
    }
    else
    {
        MotionProfile_Start(seg.target_mm, seg.cruise_mm_s);
    }

    pending_branch = seg.branch_at_fork;
    line_state_samples = 0;
    load_marker_samples = 0;
    s_now        = 0.0f;
    v_ref        = 0.0f;
    omega_cmd    = 0.0f;

    motion_state = AGV_MOTION_RUNNING;

    __set_PRIMASK(primask);
}

/* ================= DOAN DANG CHAY ================= */

static void AGV_Motion_Run(float dt)
{
    const LineSensor_Data_t *line = LineSensor_GetData();

    float v_meas = Encoder_GetCenterSpeed();
    float w_meas = Encoder_GetYawRate();

    float v_cmd;
    float w_lim;
    float k_slow;
    float zone = seg.target_mm - seg.slow_dist_mm;

    s_now = Encoder_GetCenterDistance() - s_origin;

    if (seg.line_follow && !AGV_Motion_UpdateLineState(line->status))
    {
        return;
    }

    /* ---------- 1. TIEP CAN DICH VA KIEM TRA CAM BIEN ---------- */

    if (seg.use_cruise_profile)
    {
        MotionProfile_SetCruise(
            (s_now >= zone) ? seg.slow_speed_mm_s : seg.cruise_mm_s);
    }

    if (seg.stop_on_load_marker && AGV_Motion_LoadMarkerDetected(line))
    {
        AGV_Motion_Stop(AGV_MOTION_ARRIVED);
        return;
    }

    if (pending_branch != LINE_PREF_NONE && AGV_Motion_ForkDetected(line))
    {
        LineSensor_SetPreference(pending_branch);
        pending_branch = LINE_PREF_NONE;
    }

    /* ---------- 2. QUY DAO VAN TOC / DUNG VI TRI ---------- */

    v_ref = MotionProfile_Update(s_now, dt);

    if (MotionProfile_IsDone())
    {
        AGV_Motion_Stop(AGV_MOTION_ARRIVED);
        return;
    }

    /* ---------- 3. BAM LINE ---------- */

    if (seg.line_follow == 0)
    {
        omega_cmd = 0.0f;
    }
    else
    {
        omega_cmd = LineTracking_Compute(dt, v_meas, w_meas);
    }

    /* ---------- 4. GIAM TOC KHI LECH LINE ---------- */

    k_slow = fabsf(LineTracking_GetError()) / AGV_CURVE_SLOW_REF_MM;

    if (k_slow > 1.0f)
    {
        k_slow = 1.0f;
    }

    k_slow = 1.0f - (AGV_CURVE_SLOW_GAIN * k_slow);

    v_cmd = v_ref * k_slow;

    if (v_cmd < AGV_MIN_TRACK_SPEED_MM_S)
    {
        v_cmd = (v_ref < AGV_MIN_TRACK_SPEED_MM_S) ? v_ref : AGV_MIN_TRACK_SPEED_MM_S;
    }

    /* ---------- 5. TOC DO 2 BANH ---------- */

    /* Banh trong khong dao chieu: |w| * W/2 <= v */
    w_lim = (2.0f * v_cmd) / ROBOT_TRACK_WIDTH_MM;

    omega_cmd = Limit(omega_cmd, w_lim);

    WheelControl_SetRef(
        v_cmd + (omega_cmd * ROBOT_TRACK_WIDTH_MM * 0.5f),
        v_cmd - (omega_cmd * ROBOT_TRACK_WIDTH_MM * 0.5f));
}

/* ================= NGAT DIEU KHIEN ================= */

void AGV_Motion_Tick(void)
{
    Encoder_Update(ROBOT_CONTROL_DT_S);

    LineSensor_Update();

    if (motion_state == AGV_MOTION_RUNNING || motion_state == AGV_MOTION_WAIT_LINE)
    {
        AGV_Motion_Run(ROBOT_CONTROL_DT_S);
    }
    else
    {
        WheelControl_Hold();
    }

    WheelControl_Update(ROBOT_CONTROL_DT_S);
}

/* ================= DU LIEU ================= */

AGV_MotionState_t AGV_Motion_GetState(void)
{
    return motion_state;
}

float AGV_Motion_GetDistance(void)
{
    return s_now;
}

float AGV_Motion_GetSpeedRef(void)
{
    return v_ref;
}

float AGV_Motion_GetOmegaCmd(void)
{
    return omega_cmd;
}
