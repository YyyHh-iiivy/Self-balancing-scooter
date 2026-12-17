#include <math.h>
#include <string.h>
#include "../applications/app/oled_view.h"
#include "../applications/control/balance_algorithm.h"
extern void host_write(const char *text);
extern void host_exit(int result);
#define CHECK(e) do { if(!(e)){ host_write("FAIL OLED: " #e "\n"); host_exit(1); } } while(0)

void test_oled(void)
{
    control_status_snapshot_t s={0};
    battery_snapshot_t b={0};
    oled_attitude_t a={0};
    balance_algorithm_t algorithm;
    char lines[5][22];
    struct { unsigned char before[8], pixels[8][128], after[8]; } frame;
    unsigned int i,j,lit=0;
    balance_algorithm_init(&algorithm);
    for(i=0;i<100;i++) balance_attitude_update(&algorithm,0,0,16384,10,20,30,0,0,.005f);
    balance_attitude_update(&algorithm,0,0,16384,10,20,30,3,0,.005f);
    for(i=0;i<400;i++) balance_attitude_update(&algorithm,0,0,16384,-10,-20,-30,0,0,.005f);
    CHECK(algorithm.calibrated && algorithm.gyro_bias_y_raw==-20 && algorithm.gyro_bias_z_raw==-30);
    s.state=CONTROL_STATE_RUN;
    s.calibrated=s.attitude_valid=s.mpu_valid=s.accel_trusted=s.encoder_speed_valid=1;
    s.mpu_accel_z=16384;
    s.mpu_gyro_x=10; s.mpu_gyro_y=20; s.mpu_gyro_z=30;
    s.gyro_bias_raw=10; s.gyro_bias_y_raw=20; s.gyro_bias_z_raw=30;
    s.mpu_tick=100;
    oled_attitude_update(&a,&s,100);
    for(i=0;i<100;i++) { s.mpu_tick+=20; oled_attitude_update(&a,&s,s.mpu_tick); }
    CHECK(a.valid && fabsf(a.pitch)<.01f && fabsf(a.roll)<.01f && fabsf(a.yaw)<.01f);
    s.mpu_gyro_z=1670; /* 100 degrees/s after bias subtraction. */
    for(i=0;i<50;i++) { s.mpu_tick+=20; oled_attitude_update(&a,&s,s.mpu_tick); }
    CHECK(a.yaw>99 && a.yaw<101 && fabsf(a.pitch)<.01f);
    { float yaw=a.yaw; oled_attitude_update(&a,&s,s.mpu_tick); CHECK(yaw==a.yaw); }
    s.mpu_tick+=101; s.mpu_accel_y=-2845; s.mpu_accel_z=16135;
    oled_attitude_update(&a,&s,s.mpu_tick);
    CHECK(a.pitch>9.9f && a.pitch<10.1f && fabsf(a.yaw)<.01f);
    a.valid=0; s.mpu_accel_x=2845; s.mpu_accel_y=0;
    oled_attitude_update(&a,&s,s.mpu_tick);
    CHECK(a.roll>9.9f && a.roll<10.1f && fabsf(a.pitch)<.01f);
    a.valid=0; s.mpu_accel_x=0; s.mpu_accel_z=16384;
    oled_attitude_update(&a,&s,s.mpu_tick);
    s.accel_trusted=0; s.mpu_gyro_x=174; s.mpu_gyro_z=30;
    for(i=0;i<5;i++) { s.mpu_tick+=20; oled_attitude_update(&a,&s,s.mpu_tick); }
    CHECK(a.pitch<-.99f && a.pitch>-1.01f);
    oled_attitude_update(&a,&s,s.mpu_tick+101);
    CHECK(!a.valid);
    oled_attitude_update(&a,&s,s.mpu_tick);
    CHECK(!a.valid); /* Cannot reseed on an untrusted gravity vector. */
    s.accel_trusted=1; s.mpu_tick=0xfffffff0u;
    oled_attitude_update(&a,&s,s.mpu_tick);
    s.mpu_tick=4;
    oled_attitude_update(&a,&s,4);
    CHECK(a.valid && a.pitch<0);

    s.encoder_tick=4; s.encoder_left_speed_mm_s=-123; s.encoder_right_speed_mm_s=45;
    b.valid=1; b.update_tick=4; b.voltage_cvolt=1185;
    oled_format_lines(lines,&s,&b,&a,4,0,0,0);
    CHECK(strcmp(lines[0],"RUN BALANCE")==0);
    CHECK(strcmp(lines[1],"L-123 R+045 mm/s")==0);
    CHECK(strcmp(lines[4],"BAT 11.85V ~50%")==0);
    CHECK(strstr(lines[3],"REL")!=0);
    b.voltage_cvolt=1080;
    oled_format_lines(lines,&s,&b,&a,4,1,0,0);
    CHECK(strcmp(lines[0],"STOP")==0 && strstr(lines[4],"~0%"));
    b.voltage_cvolt=1300;
    oled_format_lines(lines,&s,&b,&a,4,0,0,0);
    CHECK(strstr(lines[4],"~100%"));
    memset(&frame,0xa5,sizeof(frame));
    oled_render(frame.pixels,(const char (*)[22])lines);
    for(i=0;i<8;i++) { CHECK(frame.before[i]==0xa5 && frame.after[i]==0xa5); }
    for(i=0;i<8;i++) for(j=0;j<128;j++) if(frame.pixels[i][j])lit++;
    CHECK(lit>100 && lit<1024);
    oled_format_lines(lines,&s,&b,&a,2000,0,0,0);
    CHECK(strcmp(lines[0],"DATA STALE")==0 && strstr(lines[1],"---") && strstr(lines[4],"--.--"));
    oled_format_lines(lines,&s,&b,&a,4,0,11,0);
    CHECK(strcmp(lines[0],"FAULT 11 MOTORS OFF")==0 && strstr(lines[2],"---"));
    oled_format_lines(lines,&s,&b,&a,4,0,0,-1);
    CHECK(strcmp(lines[0],"INIT ERROR -1")==0 && strstr(lines[1],"---"));
    s.state=CONTROL_STATE_WAIT; s.calibrated=0; s.calibration_count=123;
    oled_format_lines(lines,&s,&b,&a,4,0,0,0);
    CHECK(strcmp(lines[0],"CAL 123/400 WAIT")==0);
    s.state=CONTROL_STATE_FAULT;
    oled_attitude_update(&a,&s,4);
    CHECK(!a.valid);
    host_write("PASS: OLED tilt/yaw signs, gyro calibration reset, stale/duplicate/wrapped samples, fault placeholders, battery estimate and framebuffer bounds\n");
}
