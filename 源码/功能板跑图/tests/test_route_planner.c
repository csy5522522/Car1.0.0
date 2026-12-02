/* Linking with -ffunction-sections -Wl,--gc-sections allows the host test
 * to use the firmware's footprint and obstacle checks without target I/O. */
#include "../auto_trial.c"
#include "../route_planner.h"

#include <assert.h>
#include <stdio.h>

static bool matches(TrialPoint a, TrialPoint b)
{
    return a.x == b.x && a.y == b.y;
}

static void check_path(TrialPoint start, const TrialPoint *points, size_t count,
                       TrialPoint goal)
{
    for (size_t i = 0; i < count; ++i) {
        TrialPoint next = points[i];
        assert((next.x == start.x) != (next.y == start.y));
        assert(clear_segment_with_edge(start, next, key1_boundary_leg(start, next)));
        start = next;
    }
    assert(matches(start, goal));
}

int main(void)
{
    TrialPoint points[64];
    size_t count;
    Key1ClearSegment clear = clear_segment_with_edge;

    /* Zone-1 slot 7, transformed from the radar frame into chassis field mm. */
    TrialObstacle recorded[] = {{329,267,37}, {643,2293,37},
                                {2324,1650,37}, {2286,774,37}};
    for (obstacle_count = 0; obstacle_count < 4; ++obstacle_count)
        obstacles[obstacle_count] = recorded[obstacle_count];
    assert(key1_plan_departure(points, 64, &count, clear));
    assert(count == 3 && matches(points[0], (TrialPoint){2240,2240}) &&
           matches(points[1], (TrialPoint){2075,2240}) && matches(points[2], (TrialPoint){2075,1200}));
    check_path(KEY1_START_POINT, points, count, KEY1_QR_POINT);
    assert(key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count == 1);
    check_path(KEY1_QR_POINT, points, count, KEY1_CENTER_POINT);

    /* The fitted route may detour only after completing the inward peel. */
    obstacle_count = 1;
    obstacles[0] = (TrialObstacle){1900, 2240, 37};
    assert(!clear(KEY1_PEEL_POINT, KEY1_TURN_POINT, false));
    assert(key1_plan_departure(points, 64, &count, clear));
    assert(matches(points[0], KEY1_PEEL_POINT) && !matches(points[1], KEY1_TURN_POINT));
    check_path(KEY1_START_POINT, points, count, KEY1_QR_POINT);

    /* Complete the lateral move when the forward QR corridor needs a detour. */
    obstacles[0] = (TrialObstacle){2020, 1800, 37};
    assert(clear(KEY1_PEEL_POINT, KEY1_TURN_POINT, false));
    assert(!clear(KEY1_TURN_POINT, KEY1_QR_POINT, false));
    assert(key1_plan_departure(points, 64, &count, clear));
    assert(count > 3 && matches(points[0], KEY1_PEEL_POINT) && matches(points[1], KEY1_TURN_POINT));
    check_path(KEY1_START_POINT, points, count, KEY1_QR_POINT);

    obstacles[0] = (TrialObstacle){1700,1200,37};
    assert(!clear(KEY1_QR_POINT, KEY1_CENTER_POINT, false));
    assert(key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count >= 3);
    check_path(KEY1_QR_POINT, points, count, KEY1_CENTER_POINT);
    assert(!key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 1, &count, clear));
    assert(count == 0);
    /* Slot 10 shifted to the measured radar center, plus a post in the
     * crossing. Equivalent lower/upper detours choose the proposed lower one. */
    const TrialObstacle slot10[] = {{1828,679,37},{936,575,37},{1691,1536,37},{433,714,37},
                                    {585,863,37},{614,979,37},{676,1149,37},{809,1345,37}};
    for (obstacle_count = 0; obstacle_count < ARRAY_COUNT(slot10); ++obstacle_count)
        obstacles[obstacle_count] = slot10[obstacle_count];
    obstacles[obstacle_count++] = (TrialObstacle){1700,1200,37};
    assert(key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count == 3 && matches(points[0], (TrialPoint){2075,2075}) &&
           matches(points[1], (TrialPoint){1200,2075}));
    check_path(KEY1_QR_POINT, points, count, KEY1_CENTER_POINT);
    obstacles[obstacle_count++] = (TrialObstacle){1700,2075,37};
    assert(key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count == 3 && points[0].y == 325 && points[1].y == 325);
    check_path(KEY1_QR_POINT, points, count, KEY1_CENTER_POINT);
    obstacle_count = 1;
    obstacles[0] = (TrialObstacle){1200,1200,37};
    assert(!key1_plan_leg(KEY1_QR_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count == 0);
    assert(!key1_plan_leg(KEY1_CENTER_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    obstacles[0] = (TrialObstacle){2250,2250,37};
    assert(!key1_plan_departure(points, 64, &count, clear) && count == 0);
    obstacle_count = 0;
    assert(!clear(KEY1_START_POINT, KEY1_PEEL_POINT, false));
    assert(clear(KEY1_START_POINT, KEY1_PEEL_POINT, true));
    assert(peel_inside_wall(2270.0f, 0.01f));
    assert(peel_inside_wall(2270.0f, -0.01f));
    assert(!peel_inside_wall(2270.0f, 0.5f));
    assert(!peel_inside_wall(2270.6f, 0.0f));
    assert(!key1_boundary_leg(KEY1_PEEL_POINT, KEY1_START_POINT));
    assert(!clear(KEY1_PEEL_POINT, KEY1_START_POINT, true));
    assert(!clear(KEY1_START_POINT, KEY1_TURN_POINT, true));
    assert(!clear((TrialPoint){2271, 2240}, KEY1_PEEL_POINT, true));
    assert(clear((TrialPoint){2264, 2230}, KEY1_PEEL_POINT, true));
    assert(!clear((TrialPoint){2264, 2229}, KEY1_PEEL_POINT, true));
    assert(!key1_plan_leg(KEY1_START_POINT, KEY1_QR_POINT, points, 64, &count, clear));
    assert(!key1_plan_departure(points, 1, &count, clear) && count == 0);
    assert(key1_plan_leg(KEY1_CENTER_POINT, KEY1_CENTER_POINT, points, 64, &count, clear));
    assert(count == 0);
    puts("KEY1 route tests passed");
    return 0;
}
