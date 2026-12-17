#include <math.h>
#include "../applications/comm/bluetooth_protocol.h"
#include "../applications/control/balance_algorithm.h"
#include "../applications/control/control_task.h"

extern void host_write(const char *text);
extern void host_exit(int result);
#define CHECK(expr) do { if (!(expr)) { host_write("FAIL remote: " #expr "\n"); host_exit(1); } } while (0)

void test_remote(void)
{
    bluetooth_parser_t p;
    bluetooth_command_t c;
    command_snapshot_t snapshot;
    balance_algorithm_t a;
    unsigned int i;
    int left, right;
    const char right_codes[] = {'B', 'C', 'D', 2, 3, 4};
    const char left_codes[] = {'F', 'G', 'H', 6, 7, 8};
    const char frame[] = "{1AEXBCD1234FGH}";
    bluetooth_parser_init(&p);
    CHECK(bluetooth_parse_byte(&p, 'A', 1, &c) == 1);
    CHECK(c.direction == 1 && c.speed_mm_s == 100 && c.turn_pwm == 0);
    CHECK(bluetooth_parse_byte(&p, 1, 2, &c) == 1 && c.direction == 1);
    CHECK(bluetooth_parse_byte(&p, 'E', 3, &c) == 1 && c.direction == -1);
    CHECK(bluetooth_parse_byte(&p, 5, 4, &c) == 1 && c.direction == -1);
    for (i = 0; i < sizeof(right_codes); i++)
    {
        CHECK(bluetooth_parse_byte(&p, right_codes[i], 10 + i, &c) == 1);
        CHECK(c.direction == 0 && c.speed_mm_s == 0 && c.turn_pwm == 300);
        CHECK(bluetooth_parse_byte(&p, left_codes[i], 20 + i, &c) == 1);
        CHECK(c.turn_pwm == -300);
    }
    CHECK(bluetooth_parse_byte(&p, 'Z', 30, &c) == 1);
    CHECK(c.direction == 0 && c.turn_pwm == 0);
    CHECK(bluetooth_parse_byte(&p, 0, 31, &c) == 1 && c.direction == 0);
    CHECK(bluetooth_parse_byte(&p, '?', 32, &c) == 1 && c.turn_pwm == 0);
    CHECK(bluetooth_parse_byte(&p, '\r', 33, &c) == 0);
    CHECK(bluetooth_parse_byte(&p, '\n', 34, &c) == 0);
    for (i = 0; i < 20; i++) bluetooth_parse_byte(&p, 'X', 40 + i, &c);
    CHECK(p.speed_mm_s == BALANCE_REMOTE_SPEED_MAX && c.direction == 0);
    for (i = 0; i < 20; i++) bluetooth_parse_byte(&p, 'Y', 60 + i, &c);
    CHECK(p.speed_mm_s == BALANCE_REMOTE_SPEED_MIN && c.direction == 0);
    CHECK(bluetooth_parse_byte(&p, 'A', 90, &c) == 1 && c.speed_mm_s == 50);
    for (i = 0; i < sizeof(frame) - 1; i++)
    {
        int result = bluetooth_parse_byte(&p, frame[i], 100 + i, &c);
        if (result) CHECK(c.direction == 0 && c.turn_pwm == 0);
    }
    CHECK(!p.in_frame && p.speed_mm_s == 50);
    bluetooth_parse_byte(&p, '{', 200, &c);
    CHECK(bluetooth_parse_byte(&p, 'A', 701, &c) == 1 && c.direction == 0);
    CHECK(!p.in_frame);
    CHECK(bluetooth_parse_byte(&p, 'A', 702, &c) == 1 && c.direction == 1);
    /* An arbitrarily long frame cannot overflow a payload buffer or leak commands. */
    bluetooth_parse_byte(&p, '{', 800, &c);
    for (i = 0; i < 10000; i++)
        CHECK(bluetooth_parse_byte(&p, 'A', 801 + i, &c) == 0);
    CHECK(bluetooth_parse_byte(&p, '}', 10801, &c) == 0 && !p.in_frame);

    test_tick = 1000;
    CHECK(control_task_publish_command_at(1, 100, 0, 800) == RT_EOK);
    control_task_get_command(&snapshot);
    CHECK(snapshot.update_tick == 800);
    CHECK(control_command_is_valid(&snapshot, 1300, 500));
    CHECK(!control_command_is_valid(&snapshot, 1301, 500));
    CHECK(control_task_publish_command_at(1, 100, 0, 499) == -RT_EINVAL);
    CHECK(control_task_publish_command(2, 100, 0) == -RT_EINVAL);
    CHECK(control_task_publish_command(0, 100, 0) == -RT_EINVAL);
    CHECK(control_task_publish_command(1, 201, 0) == -RT_EINVAL);
    CHECK(control_task_publish_command(0, 0, 301) == -RT_EINVAL);
    control_task_get_command(&snapshot);
    CHECK(snapshot.update_tick == 800 && snapshot.direction == 1);
    CHECK(control_task_publish_command(0, 0, 0) == RT_EOK);
    control_task_get_command(&snapshot);
    CHECK(snapshot.valid && snapshot.direction == 0 && snapshot.turn == 0);
    control_task_invalidate_command();
    control_task_get_command(&snapshot);
    CHECK(!snapshot.valid && snapshot.target_speed == 0);
    test_tick = 5;
    CHECK(control_task_publish_command_at(1, 100, 0, 0xfffffff0u) == RT_EOK);
    control_task_get_command(&snapshot);
    CHECK(control_command_is_valid(&snapshot, 5, 500));
    CHECK(!control_command_is_valid(&snapshot, 0x200, 500));

    balance_algorithm_init(&a);
    a.angle_deg = BALANCE_MIDDLE_DEG;
    balance_controller_set_command(&a, 100, 300);
    balance_controller_update(&a, 0, 0, .005f);
    CHECK(a.target_speed_mm_s > 0 && a.target_speed_mm_s <= .751f);
    CHECK(a.target_turn_pwm > 0 && a.target_turn_pwm <= 7.501f);
    CHECK(a.speed_integral > 0 && a.speed_pwm < 0); /* HAL forward lean request. */
    for (i = 0; i < 200; i++) balance_controller_update(&a, 0, 0, .005f);
    CHECK(fabsf(a.target_speed_mm_s - 100) < .001f);
    CHECK(a.target_turn_pwm == 300);
    balance_motor_mix(&a, 60, -60, .005f, 500, &left, &right);
    CHECK(left == 800 && right == 200 && a.wheel_sync_pwm == 0);
    balance_motor_mix(&a, 60, -60, .005f, BALANCE_PWM_LIMIT - 5, &left, &right);
    CHECK(left == BALANCE_PWM_LIMIT && right == BALANCE_PWM_LIMIT - 10);
    CHECK(a.turn_pwm == 5);
    a.target_turn_pwm = -300;
    balance_motor_mix(&a, -60, 60, .005f, -BALANCE_PWM_LIMIT + 5, &left, &right);
    CHECK(left == -BALANCE_PWM_LIMIT && right == -BALANCE_PWM_LIMIT + 10);
    /* Neutralization retains the balancing integral, then slews targets to zero. */
    balance_controller_set_command(&a, 0, 0);
    for (i = 0; i < 200; i++) balance_controller_update(&a, 0, 0, .005f);
    CHECK(a.target_speed_mm_s == 0 && a.target_turn_pwm == 0);
    CHECK(a.speed_integral > 0);
    balance_controller_reset(&a);
    CHECK(a.command_speed_mm_s == 0 && a.command_turn_pwm == 0 && a.turn_pwm == 0);
    CHECK(a.target_speed_mm_s == 0 && a.target_turn_pwm == 0);
    host_write("PASS: HAL Bluetooth ASCII/binary mapping, bounded speed, parameter-frame isolation, timestamp expiry/wrap, target slew and turn headroom\n");
}
