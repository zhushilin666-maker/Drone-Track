#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "vision_track.h"
#include "sensors.h"
#include "target_kf.h"
#include "gimbal_control.h"
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
static sensors_imu_sample_t sample;
int sensors_imu_get(sensors_imu_sample_t *s) { *s=sample; return s->valid; }
static uint16_t mock_zoom_mag = 1000U;
uint16_t lens_af_zoom_mag_permille(void) { return mock_zoom_mag; }
#include "vision_track_under_test.c"
#include "target_kf_under_test.c"
#include "gimbal_control_under_test.c"
static void target(uint32_t now,uint32_t x,uint32_t y)
{
    tick=now; state.valid=1; state.received_ms=now; state.age_ms=state.wire_ms=0;
    state.cx=x; state.cy=y; state.track_id=1;
}
int main(void)
{
    int32_t p,y; int i;
    assert(kp_gains[0]==GIMBAL_PITCH_KP_PERMILLE && kp_gains[1]==GIMBAL_YAW_KP_PERMILLE);
    assert(ff_scale[0]==GIMBAL_PITCH_FF_MDEG && ff_scale[1]==GIMBAL_YAW_FF_MDEG);
    assert(gyro_gain==GIMBAL_GYRO_GAIN_PERMILLE);
    assert(accel_limits[0]==GIMBAL_PITCH_ACCEL && accel_limits[1]==GIMBAL_YAW_ACCEL);
    /* Configure deterministic baseline for the non-KF PI / slew / IMU-damping tests. */
    gimbal_control_console("GIMBAL FF 0 0",1);
    gimbal_control_console("GIMBAL BIAS 0 0",1);
    gimbal_control_console("GIMBAL KD 200",1);
    gimbal_control_console("GIMBAL ACCEL 40000 80000",1);
    gimbal_control_console("GIMBAL KP 2000",1);
    assert(imu_axes[0]==-1 && imu_axes[1]==3);
    sample.valid=1;sample.sampled_ms=0;
    sample.gyro_mdps[0]=-10000;sample.gyro_mdps[2]=10000;
    vision_track_reset();gimbal_control_reset();target(0,500000,500000);
    gimbal_control_command(&p,&y,tick);assert(p==-800 && y==-1600 && imu_used);
    /* Confirm default -X/+Z also opposes negative physical motion. */
    gimbal_control_reset();sample.gyro_mdps[0]=10000;sample.gyro_mdps[2]=-10000;
    gimbal_control_command(&p,&y,tick);assert(p==800 && y==1600 && imu_used);
    memset(&sample,0,sizeof(sample));sample.valid=1;
    /* Reproduce a saturated snapshot: unchanged P scale, higher yaw ceiling. */
    vision_track_reset();gimbal_control_reset();target(1000,618360,496191);
    sample.valid=1;sample.sampled_ms=tick;sample.gyro_mdps[2]=-4089;
    running=1;target_id=state.track_id;control_at=tick-50U;output[1]=-20000;
    integral[1]=-9399000LL;
    gimbal_control_command(&p,&y,tick);
    assert(y< -20000 && y>=-VISION_YAW_MAX && !speed_limited);
    memset(&sample,0,sizeof(sample));sample.valid=1;
    vision_track_reset();gimbal_control_reset();target(0,1000000,1000000);
    gimbal_control_command(&p,&y,tick);assert(p==800 && y==-1600);
    gimbal_control_command(&p,&y,tick);assert(p==800 && y==-1600); /* duplicate poll has no ramp */
    for (i=1;i<=20;++i) {
        target((uint32_t)i*20,1000000,1000000);gimbal_control_command(&p,&y,tick);
        assert(p<=VISION_PITCH_MAX && y>=-VISION_YAW_MAX);
    }
    assert(p==16800 && y==-33600); /* Higher ceilings retain the original acceleration ramp. */
    target(420,0,0);gimbal_control_command(&p,&y,tick);assert(p==15200 && y==-30400);
    state.track_id=2;tick=440;state.received_ms=tick;
    gimbal_control_command(&p,&y,tick);assert(p==-800 && y==1600); /* new target */
    target(650,1000000,1000000);gimbal_control_command(&p,&y,tick);assert(p==800 && y==-1600); /* scheduler stall */
    state.valid=0;gimbal_control_command(&p,&y,tick);assert(!p && !y && !running);
    assert(!strcmp(gimbal_control_reason(),"VISION_INVALID_OR_STALE"));
    target(700,1000000,1000000);gimbal_control_command(&p,&y,tick+151);assert(!p && !y);
    assert(gimbal_control_console("OTHER",1)==0);
    gimbal_control_console("GIMBAL IMU 2 -3",0);assert(imu_axes[0]==-1 && imu_axes[1]==3);
    gimbal_control_console("GIMBAL IMU 2 -3",1);assert(imu_axes[0]==2 && imu_axes[1]==-3);
    gimbal_control_console("GIMBAL IMU 1 -1",1);assert(imu_axes[0]==2 && imu_axes[1]==-3);
    sample.valid=1;sample.sampled_ms=800;
    sample.gyro_mdps[1]=10000;sample.gyro_mdps[2]=-10000;
    target(800,500000,500000);gimbal_control_command(&p,&y,tick);
    assert(p==-800 && y==-1600 && imu_used); /* damping opposes aligned positive motion */
    sample.valid=0;target(820,1000000,1000000);gimbal_control_command(&p,&y,tick);assert(!p && !y);
    assert(!strcmp(gimbal_control_reason(),"IMU_INVALID_OR_STALE"));
    sample.valid=1;sample.sampled_ms=840;
    gimbal_control_console("GIMBAL BIAS 10000 10000",1);
    target(840,500000,500000);gimbal_control_command(&p,&y,tick);assert(!p && !y);
    gimbal_control_console("GIMBAL BIAS 0 0",1);
    sample.gyro_mdps[1]=-10000;sample.gyro_mdps[2]=10000;sample.sampled_ms=860;
    target(860,500000,500000);gimbal_control_command(&p,&y,tick);assert(p==800 && y==1600);
    sample.gyro_mdps[1]=10000;sample.gyro_mdps[2]=-10000;
    target(880,500000,500000);gimbal_control_command(&p,&y,tick);assert(gyro_filtered[0]==-10000); /* same timestamp */
    sample.sampled_ms=880;gimbal_control_command(&p,&y,tick);
    assert(gyro_filtered[0]==(-10000 + (int32_t)((int64_t)(20000)*20/(GIMBAL_GYRO_FILTER_MS+20))));
    gimbal_control_console("GIMBAL KD 1001",1);assert(gyro_gain==200);
    gimbal_control_console("GIMBAL IMU OFF",1);assert(!imu_axes[0] && !running);
    sample.valid=0;target(900,1000000,1000000);gimbal_control_command(&p,&y,tick);assert(p==800 && y==-1600);
    gimbal_control_reset();target(0xfffffff0U,1000000,1000000);gimbal_control_command(&p,&y,tick);
    target(4,1000000,1000000);gimbal_control_command(&p,&y,tick);assert(p==1600 && y==-3200);
    gimbal_control_console("GIMBAL IMU 2 -3",1);
    sample.valid=1;sample.gyro_mdps[1]=2000000;sample.gyro_mdps[2]=-2000000;
    for (i=1;i<=12;++i) {
        sample.sampled_ms=(uint32_t)i*20U;
        target(sample.sampled_ms,500000,500000);gimbal_control_command(&p,&y,tick);
    }
    assert(p==-VISION_PITCH_P_SCALE/3 && y==-VISION_YAW_P_SCALE/3); /* bounded gyro correction */
    /* A moving target needs nonzero speed even when its image error approaches zero.
     * Simulate a bounded first-order image plant with constant target motion. */
    gimbal_control_console("GIMBAL IMU OFF",1);gimbal_control_reset();
    {
        int32_t error=30000;
        for (i=1;i<=1500;++i) {
            target(1000U+(uint32_t)i*20U,500000,(uint32_t)(500000+error));
            gimbal_control_command(&p,&y,tick);
            error+=(1000-p)/3;
        }
        assert(error<6000 && error> -6000); /* P alone leaves about 50000 ppm */
        assert(integral[0]>0 && integral[0]<=(int64_t)VISION_PITCH_MAX*250);
        for (i=1501;i<=3000;++i) {
            target(1000U+(uint32_t)i*20U,500000,(uint32_t)(500000+error));
            gimbal_control_command(&p,&y,tick);error-=p/3;
        }
        assert(error<6000 && error> -6000); /* target stops: controller settles again */
        state.valid=0;gimbal_control_command(&p,&y,tick);assert(!p && !y && !integral[0]);
    }
    /* Measured rate equal to requested rate must not incur steady damping loss. */
    gimbal_control_console("GIMBAL IMU -1 3",1);
    gimbal_control_console("GIMBAL KP 1000",1);
    gimbal_control_console("GIMBAL KI 0 0",1);
    target(70000,500000,525000);vision_track_command(&p,&y,tick);
    sample.valid=1;sample.sampled_ms=tick;sample.gyro_mdps[0]=-p;sample.gyro_mdps[2]=0;
    {
        int32_t requested=p;
        gimbal_control_command(&p,&y,tick);assert(p==requested && !y);
    }
    gimbal_control_console("GIMBAL KP 4001",1);assert(kp_gains[0]==4001 && kp_gains[1]==4001);
    gimbal_control_console("GIMBAL KP 20000",1);assert(kp_gains[0]==20000 && kp_gains[1]==20000);
    gimbal_control_console("GIMBAL KP 20001",1);assert(kp_gains[0]==20000 && kp_gains[1]==20000);
    gimbal_control_console("GIMBAL KP 499",1);assert(kp_gains[0]==20000 && kp_gains[1]==20000);
    gimbal_control_console("GIMBAL KP 500",1);assert(kp_gains[0]==500 && kp_gains[1]==500);
    gimbal_control_console("GIMBAL KP 1000",1);assert(kp_gains[0]==1000 && kp_gains[1]==1000);
    gimbal_control_console("GIMBAL KP 2000",0);assert(kp_gains[0]==1000 && kp_gains[1]==1000);
    /* Compare moving-target transient error with rate feedback, equal speed caps. */
    {
        int64_t errors[2]={0,0};int trial;
        for (trial=0;trial<2;++trial) {
            int32_t error=0,previous=0;
            gimbal_control_console(trial?"GIMBAL KP 2000":"GIMBAL KP 1000",1);
            gimbal_control_console("GIMBAL KI 8000 16000",1);
            for (i=0;i<250;++i) {
                target(80000U+(uint32_t)i*20U,500000,(uint32_t)(500000+error));
                sample.sampled_ms=tick;sample.gyro_mdps[0]=-previous;
                gimbal_control_command(&p,&y,tick);previous=p;error+=(1000-p)/3;
                errors[trial]+=error<0?-error:error;
            }
        }
        assert(errors[1]<errors[0]*85/100);
        printf("Moving-target accumulated image error: KP1000=%lld KP2000=%lld\n",(long long)errors[0],(long long)errors[1]);
    }
    gimbal_control_console("GIMBAL IMU OFF",1);gimbal_control_reset();
    for (i=0;i<100;++i) {
        target(90000U+(uint32_t)i*20U,372138,500000);gimbal_control_command(&p,&y,tick);
    }
    assert(integral[1]>5000000 && integral[1]<=(int64_t)VISION_YAW_MAX*500);
    {
        int64_t saved=integral[1];
        target(92000,200000,500000);gimbal_control_command(&p,&y,tick);
        assert(integral[1]==saved); /* large image excursion preserves following velocity */
        state.track_id=99;target_id=1;tick+=20;state.received_ms=tick;
        gimbal_control_command(&p,&y,tick);assert(!integral[1]);
    }
    /* At 15 deg/s a 50%-limited yaw integral (10 deg/s) cannot remove steady error. */
    gimbal_control_console("GIMBAL IMU OFF",1);gimbal_control_reset();
    {
        int32_t error=0;
        for (i=0;i<3000;++i) {
            target(100000U+(uint32_t)i*20U,(uint32_t)(500000-error),500000);
            gimbal_control_command(&p,&y,tick);
            assert(y>=-VISION_YAW_MAX && y<=VISION_YAW_MAX);
            error+=(15000-y)/6;
            assert(error> -500000 && error<500000);
        }
        assert(error> -6000 && error<6000);
        assert(integral[1]>10000000 && integral[1]<=(int64_t)VISION_YAW_MAX*1000);
        printf("15deg/s target residual=%ld ppm integral_speed=%ld\n",(long)error,(long)(integral[1]/1000));
        for (i=3000;i<6000;++i) {
            target(100000U+(uint32_t)i*20U,(uint32_t)(500000-error),500000);
            gimbal_control_command(&p,&y,tick);error-=y/6;
            assert(error> -500000 && error<500000);
        }
        assert(error> -6000 && error<6000);
        state.valid=0;gimbal_control_command(&p,&y,tick);assert(!p && !y && !integral[1]);
    }
    /* At KP=4000, full-frame error reaches 40000/80000 within the 90000 ceilings. */
    gimbal_control_console("GIMBAL IMU OFF",1);
    gimbal_control_console("GIMBAL KP 4000",1);
    gimbal_control_console("GIMBAL KI 0 0",1);
    for (i=0;i<100;++i) {
        target(230000U+(uint32_t)i*20U,0,1000000);
        gimbal_control_command(&p,&y,tick);
        assert(p>=0 && p<=VISION_PITCH_MAX && y>=0 && y<=VISION_YAW_MAX);
    }
    assert(p==40000 && y==80000 && !speed_limited);
    for (i=0;i<100;++i) {
        target(232000U+(uint32_t)i*20U,1000000,0);
        gimbal_control_command(&p,&y,tick);
        assert(p>=-VISION_PITCH_MAX && p<=VISION_PITCH_MAX);
        assert(y>=-VISION_YAW_MAX && y<=VISION_YAW_MAX);
    }
    assert(p==-40000 && y==-80000 && !speed_limited);
    /* Following-speed integral uses the full ceiling. */
    target(234000U,500000,500000);
    integral[0]=-(int64_t)VISION_PITCH_MAX*1000;
    integral[1]=-(int64_t)VISION_YAW_MAX*1000;
    gimbal_control_command(&p,&y,tick);
    assert(p==-40800 && y==-81600);
    state.valid=0;gimbal_control_command(&p,&y,tick);
    assert(!p && !y && !integral[0] && !integral[1]);
    /* Maximum KP at +/-25% image error still respects both 90000 motor speed ceilings. */
    gimbal_control_console("GIMBAL ACCEL 250000 450000",1);
    gimbal_control_console("GIMBAL KP 20000",1);
    for (i=0;i<100;++i) {
        target(235000U+(uint32_t)i*20U,250000,750000);
        gimbal_control_command(&p,&y,tick);
        assert(p>=0 && p<=VISION_PITCH_MAX && y>=0 && y<=VISION_YAW_MAX);
    }
    assert(p==VISION_PITCH_MAX && y==VISION_YAW_MAX && speed_limited);
    for (i=0;i<100;++i) {
        target(237000U+(uint32_t)i*20U,750000,250000);
        gimbal_control_command(&p,&y,tick);
        assert(p>=-VISION_PITCH_MAX && p<=VISION_PITCH_MAX);
        assert(y>=-VISION_YAW_MAX && y<=VISION_YAW_MAX);
    }
    assert(p==-VISION_PITCH_MAX && y==-VISION_YAW_MAX && speed_limited);
    /* A bad value on either axis must leave both settings intact. */
    gimbal_control_console("GIMBAL KP 2000 3000",1);
    gimbal_control_console("GIMBAL KP 500 20001",1);
    gimbal_control_console("GIMBAL KP 499 20000",1);
    gimbal_control_console("GIMBAL KP 500 20000",0);
    assert(kp_gains[0]==2000 && kp_gains[1]==3000);
    /* A small error isolates the per-axis gains from the acceleration and speed limits. */
    target(239000U,495000,505000);
    {
        int32_t base_pitch,base_yaw;
        vision_track_command(&base_pitch,&base_yaw,tick);
        gimbal_control_command(&p,&y,tick);
        assert(p==base_pitch*2 && y==base_yaw*3);

        gimbal_control_console("GIMBAL KP 2000 4000",1);
        gimbal_control_command(&p,&y,tick);
        assert(p==base_pitch*2 && y==base_yaw*4);
    }
    /* Time-aligned gyro averages handle delayed images, gaps and tick wrap. */
    {
        int32_t average[2];
        gyro_history_count=3;gyro_history_head=3;
        gyro_history[0].at=100;gyro_history[0].rate[0]=1000;gyro_history[0].rate[1]=-1000;
        gyro_history[1].at=120;gyro_history[1].rate[0]=3000;gyro_history[1].rate[1]=-3000;
        gyro_history[2].at=140;gyro_history[2].rate[0]=5000;gyro_history[2].rate[1]=-5000;
        assert(gyro_average(105,135,average) && average[0]==2000 && average[1]==-2000);
        assert(!gyro_average(90,110,average)); /* no sample before interval */
        gyro_history_count=2;gyro_history_head=2;
        gyro_history[0].at=0xfffffff0U;gyro_history[0].rate[0]=1000;gyro_history[0].rate[1]=-1000;
        gyro_history[1].at=4;gyro_history[1].rate[0]=3000;gyro_history[1].rate[1]=-3000;
        assert(gyro_average(0xfffffffaU,14,average) && average[0]==2000 && average[1]==-2000);
        gyro_history[0].at=100;gyro_history[1].at=200;
        assert(!gyro_average(110,190,average)); /* missing IMU coverage */
        gimbal_control_reset();
    }
    /* Feedforward compensates camera motion, follows target speed, and resets. */
    gimbal_control_console("GIMBAL IMU -1 3",1);
    gimbal_control_console("GIMBAL FF 22883 37992",1);
    gimbal_control_console("GIMBAL KI 8000 8000",1);
    sample.valid=1; sample.gyro_mdps[0]=-10000; sample.gyro_mdps[2]=0;
    target(300000,500000,550000);state.seq=100;sample.sampled_ms=tick;
    gimbal_control_command(&p,&y,tick);
    for (i=1;i<=5;++i) {
        target(300000U+(uint32_t)i*20U,500000,550000U-(uint32_t)i*8740U);
        state.seq=100U+(uint32_t)i;sample.sampled_ms=tick;
        gimbal_control_command(&p,&y,tick);
    }
    assert(ff_rate[0]>-150 && ff_rate[0]<150); /* stationary target, moving camera */
    assert(timing.aligned>0);
    assert(integral[0]>=-((int64_t)VISION_PITCH_MAX*150L) && integral[0]<=((int64_t)VISION_PITCH_MAX*150L));
    for (i=6;i<=55;++i) {
        target(300000U+(uint32_t)i*20U,500000,506300);
        state.seq=100U+(uint32_t)i;sample.sampled_ms=tick;
        gimbal_control_command(&p,&y,tick);
    }
    assert(ff_rate[0]>9000 && ff_rate[0]<=10500); /* centered moving target */
    sample.gyro_mdps[0]=0;
    for (i=56;i<=110;++i) {
        target(300000U+(uint32_t)i*20U,500000,506300);
        state.seq=100U+(uint32_t)i;sample.sampled_ms=tick;
        gimbal_control_command(&p,&y,tick);
    }
    assert(ff_rate[0]>-150 && ff_rate[0]<150); /* target and camera stopped */
    state.track_id=2; target_id=1; tick+=20; state.received_ms=tick;
    gimbal_control_command(&p,&y,tick);assert(ff_rate[0]==0);
    {
        int trial;
        int64_t moving_error[2]={0,0}, stopping_error[2]={0,0};
        for (trial=0;trial<2;++trial) {
            int32_t error=0, previous=0;
            gimbal_control_console(trial?"GIMBAL FF 0 37992":"GIMBAL FF 0 0",1);
            gimbal_control_console("GIMBAL KP 2000",1);
            sample.gyro_mdps[0]=0;
            for (i=0;i<200;++i) {
                target(400000U+(uint32_t)i*20U,(uint32_t)(500000-error),500000);
                state.seq=1000U+(uint32_t)i;sample.sampled_ms=tick;
                sample.gyro_mdps[2]=previous;
                gimbal_control_command(&p,&y,tick);
                previous=y;
                error+=(int32_t)((int64_t)((i<100?10000:0)-y)*20000/37992);
                if (i<100) moving_error[trial]+=labs(error);
                else stopping_error[trial]+=labs(error);
            }
        }
        printf("PI/FF moving error=%lld/%lld stop error=%lld/%lld\n",
               (long long)moving_error[0],(long long)moving_error[1],
               (long long)stopping_error[0],(long long)stopping_error[1]);
        assert(moving_error[1]<moving_error[0] && stopping_error[1]<stopping_error[0]);
    }
    gimbal_control_console("GIMBAL FF 0 0",1);
    gimbal_control_console("GIMBAL TIMING RESET",0);
    gimbal_control_console("GIMBAL ALIGN 0",1);assert(!ff_align);
    gimbal_control_console("GIMBAL ALIGN 1",0);assert(!ff_align);
    gimbal_control_console("GIMBAL ALIGN 1",1);assert(ff_align);
    target(500000,500000,500000);state.seq=500;state.received_ms=tick-3;
    sample.sampled_ms=tick;gimbal_control_command(&p,&y,tick);
    target(500020,500000,500000);state.seq=501;state.received_ms=tick-7;
    sample.sampled_ms=tick;gimbal_control_command(&p,&y,tick);
    assert(timing.calls==2 && timing.intervals==1 && timing.interval_max==20);
    assert(timing.frames==2 && timing.wait_max==7 && timing.wait_bins[0]==1 && timing.wait_bins[1]==1);
    gimbal_control_console("GIMBAL TIMING",0);
    /* A visual capture older than available IMU history must use the fallback. */
    gimbal_control_console("GIMBAL FF 0 37992",1);
    gimbal_control_console("GIMBAL TIMING RESET",0);
    target(501000,500000,500000);state.seq=600;state.age_ms=80;sample.sampled_ms=tick;
    gimbal_control_command(&p,&y,tick);
    target(501020,500000,500000);state.seq=601;state.age_ms=80;sample.sampled_ms=tick;
    gimbal_control_command(&p,&y,tick);
    assert(timing.fallback==1 && timing.aligned==0);
    gimbal_control_console("GIMBAL FF 0 0",1);
    gimbal_control_console("GIMBAL STATUS",0);
    /* Verify Zoom-FOV adaptive gain scaling: 4.0x zoom scales proportional speed by 1/4 for same pixel offset. */
    {
        int32_t p1x = 0, y1x = 0, p4x = 0, y4x = 0;
        gimbal_control_console("GIMBAL IMU OFF", 1);
        gimbal_control_console("GIMBAL KP 2000", 1);
        gimbal_control_console("GIMBAL KI 0 0", 1);
        gimbal_control_console("GIMBAL ACCEL 600000 600000", 1);
        mock_zoom_mag = 1000U;
        gimbal_control_reset(); target(600000, 600000, 500000);
        gimbal_control_command(&p1x, &y1x, tick);
        mock_zoom_mag = 4000U;
        gimbal_control_reset(); target(601000, 600000, 500000);
        gimbal_control_command(&p4x, &y4x, tick);
        assert(y1x < 0 && y4x == y1x / 4);
        mock_zoom_mag = 1000U;
    }
    puts("PASS: gimbal slew, takeover reset, target change, wrap, gyro mapping/filter/bias, IMU failure and configuration guard");
    return 0;
}
