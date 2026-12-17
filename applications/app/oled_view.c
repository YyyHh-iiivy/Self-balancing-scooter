#include "oled_view.h"
#include "oled_font.h"
#include "../control/balance_config.h"
#include <math.h>

#include <string.h>

#define RAD_PER_DEG 0.01745329252f
#define DEG_PER_RAD 57.29577951f

static float clamp(float v, float lo, float hi)
{ return v < lo ? lo : v > hi ? hi : v; }

void oled_attitude_update(oled_attitude_t *a, const control_status_snapshot_t *s, rt_tick_t now)
{
    float ax = -(float)s->mpu_accel_y, ay = s->mpu_accel_x, az = s->mpu_accel_z;
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    float w, x, y, z, dt, gx, gy, gz;
    rt_tick_t ticks = s->mpu_tick - a->sample_tick;
    if (!s->calibrated || !s->mpu_valid || !s->attitude_valid ||
        s->state == CONTROL_STATE_FAULT || norm < 10.0f ||
        (rt_tick_t)(now - s->mpu_tick) > rt_tick_from_millisecond(100))
    {
        a->valid = 0;
        return;
    }
    if (a->valid && ticks == 0) return;
    if (!a->valid || ticks > rt_tick_from_millisecond(100))
    {
        float roll, pitch, cr, sr, cp, sp;
        a->valid = 0;
        if (!s->accel_trusted) return;
        roll = atan2f(ay, az);
        pitch = atan2f(-ax, sqrtf(ay*ay + az*az));
        cr = cosf(roll*.5f); sr = sinf(roll*.5f);
        cp = cosf(pitch*.5f); sp = sinf(pitch*.5f);
        a->q[0] = cr*cp; a->q[1] = sr*cp;
        a->q[2] = cr*sp; a->q[3] = -sr*sp;
        /* Gravity seeds tilt; yaw zero is relative to this initialization. */
    }
    else
    {
        dt = (float)ticks / RT_TICK_PER_SECOND;
        /* Vehicle axes: forward=-sensor Y, left=sensor X, up=sensor Z. */
        gx = -(s->mpu_gyro_y - s->gyro_bias_y_raw) * (RAD_PER_DEG/BALANCE_GYRO_SCALE);
        gy = (s->mpu_gyro_x - s->gyro_bias_raw) * (RAD_PER_DEG/BALANCE_GYRO_SCALE);
        gz = (s->mpu_gyro_z - s->gyro_bias_z_raw) * (RAD_PER_DEG/BALANCE_GYRO_SCALE);
        w=a->q[0]; x=a->q[1]; y=a->q[2]; z=a->q[3];
        if (s->accel_trusted)
        {
            float vx=2*(x*z-w*y), vy=2*(w*x+y*z), vz=w*w-x*x-y*y+z*z;
            ax/=norm; ay/=norm; az/=norm;
            /* Proportional gravity correction, no magnetic heading observation. */
            gx += 2.0f*(ay*vz-az*vy);
            gy += 2.0f*(az*vx-ax*vz);
            gz += 2.0f*(ax*vy-ay*vx);
        }
        dt *= .5f;
        a->q[0] += (-x*gx-y*gy-z*gz)*dt;
        a->q[1] += (w*gx+y*gz-z*gy)*dt;
        a->q[2] += (w*gy-x*gz+z*gx)*dt;
        a->q[3] += (w*gz+x*gy-y*gx)*dt;
    }
    w=a->q[0]; x=a->q[1]; y=a->q[2]; z=a->q[3];
    norm=sqrtf(w*w+x*x+y*y+z*z);
    if (!isfinite(norm) || norm < .1f) { a->valid=0; return; }
    w/=norm; x/=norm; y/=norm; z/=norm;
    a->q[0]=w; a->q[1]=x; a->q[2]=y; a->q[3]=z;
    /* Nose-down pitch matches the balance angle near upright. */
    a->pitch = -asinf(clamp(2*(w*y-z*x), -1, 1))*DEG_PER_RAD;
    a->roll = atan2f(2*(w*x+y*z), 1-2*(x*x+y*y))*DEG_PER_RAD;
    a->yaw = atan2f(2*(w*z+x*y), 1-2*(y*y+z*z))*DEG_PER_RAD;
    a->sample_tick = s->mpu_tick;
    a->valid = 1;
}

static void angle_text(char out[8], float value)
{
    int v=(int)(clamp(fabsf(value),0,180)*10+.5f);
    rt_snprintf(out,8,"%c%03d.%d",value<0?'-':'+',v/10,v%10);
}

void oled_format_lines(char lines[5][22], const control_status_snapshot_t *s,
                        const battery_snapshot_t *b, const oled_attitude_t *a,
                        rt_tick_t now, int stop, unsigned int safety_fault, int startup_error)
{
    unsigned int fault=safety_fault ? safety_fault : s->fault_code;
    int fresh=(rt_tick_t)(now-s->mpu_tick)<=rt_tick_from_millisecond(100);
    memset(lines,0,5*22);
    if (startup_error) rt_snprintf(lines[0],22,"INIT ERROR %d",startup_error);
    else if (fault || s->state==CONTROL_STATE_FAULT) rt_snprintf(lines[0],22,"FAULT %u MOTORS OFF",fault);
    else if (s->state==CONTROL_STATE_INIT) rt_snprintf(lines[0],22,"INIT");
    else if (!s->calibrated) rt_snprintf(lines[0],22,"CAL %03u/400 %s",(unsigned)s->calibration_count,stop?"STOP":"WAIT");
    else if (stop) rt_snprintf(lines[0],22,"STOP");
    else if (!fresh) rt_snprintf(lines[0],22,"DATA STALE");
    else rt_snprintf(lines[0],22,"%s %s",s->state==CONTROL_STATE_RUN?"RUN":"WAIT",s->remote_valid?"BT":"BALANCE");

    if (!startup_error && !fault && s->state!=CONTROL_STATE_FAULT && s->encoder_speed_valid &&
        (rt_tick_t)(now-s->encoder_tick)<=rt_tick_from_millisecond(100))
        rt_snprintf(lines[1],22,"L%+04d R%+04d mm/s",
            (int)clamp(s->encoder_left_speed_mm_s,-999,999),
            (int)clamp(s->encoder_right_speed_mm_s,-999,999));
    else rt_snprintf(lines[1],22,"L --- R --- mm/s");
    if (a->valid && fresh && !fault && !startup_error && s->state!=CONTROL_STATE_FAULT)
    {
        char p[8],r[8],y[8];
        angle_text(p,a->pitch); angle_text(r,a->roll); angle_text(y,a->yaw);
        rt_snprintf(lines[2],22,"P%s R%s",p,r);
        rt_snprintf(lines[3],22,"Y%s REL deg",y);
    }
    else
    {
        rt_snprintf(lines[2],22,"P ---    R ---");
        rt_snprintf(lines[3],22,"Y ---    REL deg");
    }
    if (b->valid && (rt_tick_t)(now-b->update_tick)<=rt_tick_from_millisecond(BALANCE_BATTERY_AGE_MS))
    {
        /* Same voltage-only estimate as HAL show.c; not a coulomb counter. */
        int percent=(int)clamp(((int)b->voltage_cvolt-1110)*2/3,0,100);
        rt_snprintf(lines[4],22,"BAT %u.%02uV ~%d%%",b->voltage_cvolt/100,b->voltage_cvolt%100,percent);
    }
    else rt_snprintf(lines[4],22,"BAT --.--V  --%%");
}

void oled_render(unsigned char pixels[8][128], const char lines[5][22])
{
    unsigned int row,col,x,y;
    memset(pixels,0,8*128);
    for(row=0;row<5;row++) for(col=0;col<21 && lines[row][col];col++)
    {
        unsigned char ch=(unsigned char)lines[row][col];
        if(ch<32 || ch>126) ch='?';
        for(x=0;x<6;x++) for(y=0;y<12;y++)
            if(oled_asc2_1206[ch-32][x*2+y/8] & (0x80u>>(y%8)))
            {
                unsigned int py=row*12+y;
                pixels[7-py/8][col*6+x] |= 1u<<(7-py%8);
            }
    }
}
