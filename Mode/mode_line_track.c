/**
 * @file    mode_line_track.c
 * @brief   M2: H题Task2 循黑线顺时针一圈 + 精确停A点
 *
 * 【策略】
 *   直道40cm/s, 弯道20cm/s, 弯道偏置辅助
 *   丢线时主动右偏(内偏)找回线
 *   停车: >12s+>550cm后, >=3路黑/20s超时/610cm兜底 → 抱死
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"
#include <math.h>
#include <stdio.h>

typedef enum { PHASE_ACCEL, PHASE_RUN, PHASE_STOP } Task2Phase;

static DualSpeedController g_sc;
static SteerController     g_st;
static Task2Phase g_phase;
static float g_dist, g_spd, g_tgt;
static uint32_t g_start_ms, g_lap_ms;
static float g_err;
static float g_start_yaw;

static float nyaw(float y) {
    while(y<0)y+=360; while(y>=360)y-=360; return y;
}
static float yerr(float t, float a) {
    float d=t-a; while(d>180)d-=360; while(d<-180)d+=360; return(d>0)?d:-d;
}

/* 弯道偏置: 两段弯道都右转辅助 */
static float bias(float d)
{
    float b=0, T=CURVE_TRANSITION_CM;
    /* BC弯道 */
    if(d>=SEG_AB_STRAIGHT_END_CM && d<SEG_AB_STRAIGHT_END_CM+T)
        b=CURVE_STEER_BIAS*(d-SEG_AB_STRAIGHT_END_CM)/T;
    else if(d>=SEG_AB_STRAIGHT_END_CM+T && d<SEG_BC_CURVE_END_CM-T)
        b=CURVE_STEER_BIAS;
    else if(d>=SEG_BC_CURVE_END_CM-T && d<SEG_BC_CURVE_END_CM)
        b=CURVE_STEER_BIAS*(SEG_BC_CURVE_END_CM-d)/T;
    /* DA弯道 */
    else if(d>=SEG_CD_STRAIGHT_END_CM && d<SEG_CD_STRAIGHT_END_CM+T)
        b=CURVE_STEER_BIAS*(d-SEG_CD_STRAIGHT_END_CM)/T;
    else if(d>=SEG_CD_STRAIGHT_END_CM+T && d<TRACK_TOTAL_LENGTH_CM-T)
        b=CURVE_STEER_BIAS;
    else if(d>=TRACK_TOTAL_LENGTH_CM-T)
        b=CURVE_STEER_BIAS*(TRACK_TOTAL_LENGTH_CM-d)/T;
    return b;
}

/* 速度规划: 直道40, 弯道20 */
static float speed_plan(float d)
{
    if((d>=SEG_AB_STRAIGHT_END_CM && d<SEG_BC_CURVE_END_CM) ||
       (d>=SEG_CD_STRAIGHT_END_CM && d<TRACK_TOTAL_LENGTH_CM))
        return TASK2_SPEED_CM_S * CURVE_SPEED_FACTOR;   /* 弯道20 */
    return TASK2_SPEED_CM_S;                              /* 直道40 */
}

/* ================================================================== */

static void init(void)
{
    int16_t bp=(int16_t)(ROBOT_PWM_OFFSET+ROBOT_PWM_SLOPE*TASK2_SPEED_CM_S);
    Speed_Init(&g_sc, bp);
    Speed_SetTarget(&g_sc, TASK2_SPEED_CM_S);
    Speed_ResetDistance(&g_sc);
    Steer_Init(&g_st);
    Steer_SetEnabled(&g_st, 1);

    g_phase=PHASE_ACCEL; g_dist=0; g_spd=0;
    g_tgt=TASK2_SPEED_CM_S; g_err=0;
    g_start_yaw=g_yaw;
    g_start_ms=g_sys_time_ms;

    LCD_Clear(WHITE);
    LCD_ShowString(0,0,"M2:H-Task2 LAP",BLACK,WHITE);
}

static void update(float dt)
{
    char buf[32];
    float dc, sd, lt, rt;
    int16_t pa, pb;

    /* 1. 里程 */
    {
        float dl=(float)g_enc_left_delta*ROBOT_MM_PER_PULSE*0.1f;
        float dr=(float)g_enc_right_delta*ROBOT_MM_PER_PULSE*0.1f;
        dc=(dl+dr)*0.5f;
        g_dist+=dc;
        Speed_UpdateEncoders(&g_sc, g_enc_left_delta, g_enc_right_delta, 1, 1);
        if(dt>0.001f) g_spd=dc/dt;
    }

    /* 2. 阶段+速度 */
    switch(g_phase){
    case PHASE_ACCEL:
        g_tgt=TASK2_SPEED_CM_S*0.5f;
        if(g_spd>TASK2_SPEED_CM_S*0.4f) g_phase=PHASE_RUN;
        break;
    case PHASE_RUN:
        g_tgt=speed_plan(g_dist);
        break;
    case PHASE_STOP:
    default:
        g_tgt=0; break;
    }

    /* 3. 停车: >12s + >550cm 后 */
    {
        uint32_t el=g_sys_time_ms-g_start_ms;
        if(el>12000 && g_dist>580.0f){
            if(g_gs_line_count>=3                     /* >=3路黑 */
               || g_gs_line_count>=4                   /* >=4路黑 */
               || el>20000                             /* 20s超时 */
               || g_dist>=610.0f                       /* 610cm兜底 */
               || yerr(g_start_yaw,g_yaw)<15.0f)       /* yaw辅助 */
            {
                g_phase=PHASE_STOP; g_tgt=0;
            }
        }
    }

    /* 4. 转向: PID + 弯道偏置 + 丢线右偏 */
    sd=Steer_Compute(&g_st, g_gs_position, g_gs_line_detected, dt)
       + bias(g_dist);
    /* 丢线时主动右偏(顺时针内偏)找回线 */
    if(!g_gs_line_detected)
        sd+=80.0f;   /* 右偏80mm/s */

    lt=g_tgt+sd*0.05f;
    rt=g_tgt-sd*0.05f;
    if(lt<3)lt=3; if(rt<3)rt=3;
    Speed_SetDifferential(&g_sc, lt, rt);

    /* 5. BASE_PWM + 右轮补偿 + 驱动 */
    {
        int16_t bp=(int16_t)(ROBOT_PWM_OFFSET+ROBOT_PWM_SLOPE*g_tgt);
        g_sc.left.base_pwm=bp; g_sc.right.base_pwm=bp;
    }
    Speed_ControlUpdate(&g_sc, dt, &pa, &pb);
    pb=(int16_t)((float)pb*ROBOT_PWM_RIGHT_FACTOR);
    if(!g_emergency_stop && g_phase!=PHASE_STOP){
        Motor_Set_Speed(pa, pb, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left=pa; g_pwm_right=pb;
    }else{
        Motor_Stop(); g_pwm_left=0; g_pwm_right=0;
    }

    /* 6. LCD */
    { static uint8_t r=0; if(++r>=20){ r=0;
        uint32_t el=g_sys_time_ms-g_start_ms;
        snprintf(buf,32,"T:%d.%02d Y:%3.0f",(int)(el/1000),(int)((el%1000)/10),g_yaw);
        LCD_ShowString(0,48,buf,BLACK,WHITE);
        snprintf(buf,32,"D:%d S:%d/%d",(int)g_dist,(int)g_spd,(int)g_tgt);
        LCD_ShowString(0,64,buf,BLACK,WHITE);
        char gs[9]; Grayscale_Visualize(g_gs_values,gs);
        snprintf(buf,32,"GS:%s n=%d %s",gs,g_gs_line_count,
            g_gs_line_detected?"":"LOST");
        LCD_ShowString(0,80,buf,(g_gs_line_count>=3)?RED:BLACK,WHITE);
    }}
}

static uint8_t is_done(void)
{
    if(g_phase==PHASE_STOP){
        g_lap_ms=g_sys_time_ms-g_start_ms;
        g_err=g_dist-TRACK_TOTAL_LENGTH_CM;
        if(g_err<0)g_err=-g_err;
        return 1;
    }
    if(g_sys_time_ms-g_start_ms>30000)return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_sc); Steer_SetEnabled(&g_st,0); Motor_Stop();
    g_pwm_left=0; g_pwm_right=0;

    char buf[32]; LCD_Clear(WHITE);
    LCD_ShowString(0,0,"M2:H-Task2 DONE",GREEN,WHITE);
    snprintf(buf,32,"Time: %d.%02ds",(int)(g_lap_ms/1000),(int)((g_lap_ms%1000)/10));
    LCD_ShowString(0,24,buf,BLACK,WHITE);
    snprintf(buf,32,"Dist: %d / %dcm",(int)g_dist,(int)TRACK_TOTAL_LENGTH_CM);
    LCD_ShowString(0,48,buf,BLACK,WHITE);
    snprintf(buf,32,"Err: %.1fcm",g_err);
    LCD_ShowString(0,72,buf,(g_err<=2.0f)?GREEN:RED,WHITE);
    LCD_ShowString(0,96,(g_err<=2.0f)?"PASS!":"FAIL",(g_err<=2.0f)?GREEN:RED,WHITE);
}

const ModeInterface mode_line_track={
    .init=init,.update=update,.is_done=is_done,.stop=stop,
    .name="M2:H-Task2 LAP",
};
