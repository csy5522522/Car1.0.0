#ifndef KEY1_ROUTE_PLANNER_H
#define KEY1_ROUTE_PLANNER_H

#include "auto_trial.h"

/* Field coordinates used by the chassis. For the zone-1 display subtract
 * each component from 2400. The chassis retains its starting heading. */
#define KEY1_START_POINT   ((TrialPoint){2270, 2240})
#define KEY1_PEEL_POINT    ((TrialPoint){2240, 2240})
#define KEY1_TURN_POINT    ((TrialPoint){2075, 2240})
#define KEY1_QR_POINT      ((TrialPoint){2075, 1200})
#define KEY1_CENTER_POINT  ((TrialPoint){1200, 1200})

typedef bool (*Key1ClearSegment)(TrialPoint from, TrialPoint to, bool start_edge);

/* Use on nominal leg endpoints for both planning and in-motion checks. */
bool key1_boundary_leg(TrialPoint from, TrialPoint to);

/* Output excludes the start and includes the goal. On failure *count is zero.
 * An already-reached goal succeeds with zero points if its footprint is clear. */
bool key1_plan_leg(TrialPoint start, TrialPoint goal, TrialPoint *route,
                   size_t capacity, size_t *count, Key1ClearSegment is_clear);
bool key1_plan_departure(TrialPoint *route, size_t capacity, size_t *count,
                         Key1ClearSegment is_clear);

#endif
