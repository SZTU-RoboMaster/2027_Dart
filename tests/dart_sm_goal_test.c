#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dart_sm.h"
#include "detached_reload_strategy.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

/* 使用不同的标定值确认最终读取了正确目标的参数。 */
static const dart_parameters_t parameters = {
    .trigger_distance = {{0}, {-60.0f}, {-80.0f}},
    .yaw_position = {0.0f, 74.0f, 90.0f},
    .push_back_position = 5.0f,
    .action_timeout_ms = 5000U,
    .homing_timeout_ms = 5000U,
    .aim_timeout_ms = 10000U,
    .initial_dart_preloaded = true,
};
static const dart_platform_ops_t platform = {0};
static const dart_goal_t goals[] = {
    DART_GOAL_NONE, DART_GOAL_FRONT, DART_GOAL_BASE,
    (dart_goal_t)3, (dart_goal_t)99, (dart_goal_t)-1,
};

typedef struct {
    dart_sm_t sm;
    detached_reload_strategy_context_t reload;
    dart_feedback_t feedback;
    vision_target_t vision;
    referee_status_t referee;
} fixture_t;

static void setup(fixture_t *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    detached_reload_strategy_setup(&fixture->reload, &parameters);
    dart_sm_init(&fixture->sm, &platform, detached_reload_strategy_ops(),
                 &fixture->reload, &parameters, 1000U);
    /* 跳过物理回零，专门验证待机之后的命令和数组读取。 */
    fixture->sm.status.state = DART_STATE_STANDBY;
    fixture->sm.status.homed = true;
    for (unsigned axis = 0U; axis < DART_AXIS_COUNT; ++axis) {
        fixture->feedback.online[axis] = true;
    }
}

static void send_command(fixture_t *fixture, dart_command_type_t type, dart_goal_t goal)
{
    dart_command_t command = {
        .sequence = 1000U, .timestamp_ms = 1000U, .type = type, .goal = goal,
    };
    dart_sm_command(&fixture->sm, &command, 1000U);
}

static void step(fixture_t *fixture, uint32_t now_ms)
{
    dart_sm_step(&fixture->sm, &fixture->feedback,
                 &fixture->vision, &fixture->referee, now_ms);
}

static void test_start_goal_matrix(void)
{
    unsigned cases = 0U;
    for (unsigned selected = 0U; selected < sizeof(goals) / sizeof(goals[0]); ++selected) {
        for (unsigned requested = 0U; requested < sizeof(goals) / sizeof(goals[0]); ++requested) {
            fixture_t fixture;
            setup(&fixture);
            fixture.sm.status.goal = goals[selected];
            fixture.sm.status.shot_index = 2U;
            dart_sm_t before = fixture.sm;
            send_command(&fixture, DART_COMMAND_START_CYCLE, goals[requested]);

            dart_goal_t effective = goals[requested] == DART_GOAL_NONE ?
                                    goals[selected] : goals[requested];
            if (effective == DART_GOAL_FRONT || effective == DART_GOAL_BASE) {
                CHECK(fixture.sm.status.state == DART_STATE_PREPARE);
                CHECK(fixture.sm.status.goal == effective);
                CHECK(fixture.sm.status.shot_index == 0U);
                step(&fixture, 1000U);
                CHECK(fixture.sm.status.state == DART_STATE_RELOAD);
                step(&fixture, 1001U);
                CHECK(fixture.sm.status.state == DART_STATE_AIM);
                step(&fixture, 1002U);
                CHECK(fixture.sm.status.state == DART_STATE_AIM);
                CHECK(fixture.sm.output.target[DART_AXIS_TRIGGER] ==
                      (effective == DART_GOAL_FRONT ? -60.0f : -80.0f));
                CHECK(fixture.sm.output.target[DART_AXIS_YAW] ==
                      (effective == DART_GOAL_FRONT ? 74.0f : 90.0f));
            } else {
                /* 无效命令不能覆盖已选目标、重置发数或更改其他状态。 */
                CHECK(memcmp(&fixture.sm, &before, sizeof(before)) == 0);
            }
            ++cases;
        }
    }
    printf("PASS: %u selected/requested goal combinations\n", cases);
}

static void test_start_outside_standby(void)
{
    unsigned cases = 0U;
    for (unsigned state = DART_STATE_BOOT; state <= DART_STATE_FAULT_LATCHED; ++state) {
        if (state == DART_STATE_STANDBY) continue;
        for (unsigned requested = 0U; requested < sizeof(goals) / sizeof(goals[0]); ++requested) {
            fixture_t fixture;
            setup(&fixture);
            fixture.sm.status.state = (dart_state_t)state;
            fixture.sm.status.goal = DART_GOAL_FRONT;
            fixture.sm.status.shot_index = 2U;
            dart_sm_t before = fixture.sm;
            send_command(&fixture, DART_COMMAND_START_CYCLE, goals[requested]);
            CHECK(memcmp(&fixture.sm, &before, sizeof(before)) == 0);
            ++cases;
        }
    }
    printf("PASS: %u start commands outside standby leave the state unchanged\n", cases);
}

static void test_goal_selection(void)
{
    for (unsigned index = 0U; index < sizeof(goals) / sizeof(goals[0]); ++index) {
        fixture_t fixture;
        setup(&fixture);
        fixture.sm.status.goal = DART_GOAL_FRONT;
        send_command(&fixture, DART_COMMAND_SELECT_GOAL, goals[index]);
        CHECK(fixture.sm.status.state == DART_STATE_STANDBY);
        CHECK(fixture.sm.status.goal ==
              (goals[index] == DART_GOAL_BASE ? DART_GOAL_BASE : DART_GOAL_FRONT));
    }
    puts("PASS: SELECT_GOAL only accepts FRONT and BASE");
}

static void test_invalid_internal_goal(void)
{
    const dart_state_t states[] = {DART_STATE_PREPARE, DART_STATE_AIM};
    unsigned cases = 0U;
    for (unsigned state = 0U; state < sizeof(states) / sizeof(states[0]); ++state) {
        for (unsigned goal = 0U; goal < sizeof(goals) / sizeof(goals[0]); ++goal) {
            if (goals[goal] == DART_GOAL_FRONT || goals[goal] == DART_GOAL_BASE) continue;
            fixture_t fixture;
            setup(&fixture);
            fixture.sm.status.state = states[state];
            fixture.sm.status.goal = goals[goal];
            step(&fixture, 1000U);
            CHECK(fixture.sm.status.state == DART_STATE_RECOVERING);
            CHECK(fixture.sm.status.fault == DART_FAULT_PARAMETER_INVALID);
            CHECK(!fixture.sm.output.launcher_open);
            CHECK(fixture.sm.output.mode[DART_AXIS_TRIGGER] == DART_AXIS_MODE_DISABLED);
            CHECK(fixture.sm.output.mode[DART_AXIS_YAW] == DART_AXIS_MODE_DISABLED);
            ++cases;
        }
    }
    printf("PASS: %u invalid internal goals enter recovery before array access\n", cases);
}

int main(void)
{
    test_start_goal_matrix();
    test_start_outside_standby();
    test_goal_selection();
    test_invalid_internal_goal();
    return EXIT_SUCCESS;
}
