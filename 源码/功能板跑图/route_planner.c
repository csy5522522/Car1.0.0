#include "route_planner.h"

/* The main lane centers are 325, 1200 and 2075. Additional samples in
 * the broad outer lanes allow passing a post when the lane center is blocked.
 * Endpoints are added verbatim, so a measured position never gets snapped. */
static const int16_t lanes[] = {325, 1200, 2075, 250, 400, 2000, 2150};
enum { MAX_AXES = sizeof lanes / sizeof lanes[0] + 2, MAX_NODES = MAX_AXES * MAX_AXES };
enum { NONE = UINT8_MAX };

static bool same_point(TrialPoint a, TrialPoint b)
{
    return a.x == b.x && a.y == b.y;
}

bool key1_boundary_leg(TrialPoint a, TrialPoint b)
{
    return same_point(a, KEY1_START_POINT) && same_point(b, KEY1_PEEL_POINT);
}

static bool passable(TrialPoint a, TrialPoint b, Key1ClearSegment is_clear)
{
    return is_clear(a, b, false);
}

static uint8_t axis_index(int16_t *axis, uint8_t *count, int16_t value)
{
    for (uint8_t i = 0; i < *count; ++i) {
        if (axis[i] == value) return i;
    }
    axis[*count] = value;
    return (*count)++;
}

typedef struct {
    int16_t xs[MAX_AXES], ys[MAX_AXES];
    uint8_t nx, ny;
    uint32_t distance[MAX_NODES];
    uint8_t parent[MAX_NODES];
    bool visited[MAX_NODES];
} Search;

static TrialPoint position(const Search *search, uint8_t node)
{
    return (TrialPoint){search->xs[node % search->nx], search->ys[node / search->nx]};
}

static void relax(Search *search, uint8_t from, uint8_t to, Key1ClearSegment is_clear)
{
    if (search->visited[to] || from == to) return;
    TrialPoint a = position(search, from), b = position(search, to);
    int dx = b.x - a.x, dy = b.y - a.y;
    /* Every additional stop costs time; checking long edges directly avoids
     * needless stops at intermediate samples of the same clear straight. */
    uint32_t cost = search->distance[from] + (uint32_t)((dx < 0 ? -dx : dx) +
                                                         (dy < 0 ? -dy : dy)) + 30u;
    if (cost >= search->distance[to] || !passable(a, b, is_clear)) return;
    search->distance[to] = cost;
    search->parent[to] = from;
}

static bool in_field(TrialPoint p)
{
    return p.x >= 0 && p.y >= 0 && p.x <= 2400 && p.y <= 2400;
}

bool key1_plan_leg(TrialPoint start, TrialPoint goal, TrialPoint *route,
                   size_t capacity, size_t *count, Key1ClearSegment is_clear)
{
    if (!count) return false;
    *count = 0;
    if (!is_clear || !in_field(start) || !in_field(goal)) return false;
    if (same_point(start, goal)) return passable(start, goal, is_clear);
    if (!route || !capacity) return false;
    if ((start.x == goal.x || start.y == goal.y) && passable(start, goal, is_clear)) {
        route[0] = goal;
        *count = 1;
        return true;
    }

    Search search = {0};
    const bool crossing_to_center = same_point(goal, KEY1_CENTER_POINT);
    for (size_t i = 0; i < sizeof lanes / sizeof lanes[0]; ++i) {
        axis_index(search.xs, &search.nx, lanes[i]);
        /* Equal-cost paths use the first node visited. At the center crossing,
         * prefer the lower display corridor (larger chassis field Y). */
        axis_index(search.ys, &search.ny, crossing_to_center ? 2400 - lanes[i] : lanes[i]);
    }
    uint8_t sx = axis_index(search.xs, &search.nx, start.x);
    uint8_t sy = axis_index(search.ys, &search.ny, start.y);
    uint8_t gx = axis_index(search.xs, &search.nx, goal.x);
    uint8_t gy = axis_index(search.ys, &search.ny, goal.y);
    uint8_t source = sy * search.nx + sx, target = gy * search.nx + gx;
    uint8_t nodes = search.nx * search.ny;
    for (uint8_t i = 0; i < nodes; ++i) search.distance[i] = UINT32_MAX;
    search.distance[source] = 0;
    for (;;) {
        uint8_t best = NONE;
        uint32_t lowest = UINT32_MAX;
        for (uint8_t i = 0; i < nodes; ++i) {
            if (!search.visited[i] && search.distance[i] < lowest) {
                best = i;
                lowest = search.distance[i];
            }
        }
        if (best == NONE) return false;
        if (best == target) break;
        search.visited[best] = true;
        uint8_t row = best / search.nx, column = best % search.nx;
        for (uint8_t x = 0; x < search.nx; ++x)
            relax(&search, best, row * search.nx + x, is_clear);
        for (uint8_t y = 0; y < search.ny; ++y)
            relax(&search, best, y * search.nx + column, is_clear);
    }

    size_t steps = 0;
    for (uint8_t node = target; node != source; node = search.parent[node]) ++steps;
    if (steps > capacity) return false;
    *count = steps;
    for (uint8_t node = target; node != source; node = search.parent[node])
        route[--steps] = position(&search, node);
    return true;
}

bool key1_plan_departure(TrialPoint *route, size_t capacity, size_t *count,
                         Key1ClearSegment is_clear)
{
    if (!count) return false;
    *count = 0;
    if (!route || capacity < 2 || !is_clear) return false;
    const TrialPoint peel = KEY1_PEEL_POINT, turn = KEY1_TURN_POINT, qr = KEY1_QR_POINT;
    size_t following = 0;
    /* No detour can leave the wall before the mandatory straight release. */
    if (!is_clear(KEY1_START_POINT, peel, true) || !passable(peel, peel, is_clear)) return false;
    route[0] = peel;
    size_t kept = 1;
    /* Continue right on the start row until aligned with the QR lane. */
    if (capacity >= 3 && passable(peel, turn, is_clear)) route[kept++] = turn;
    do {
        if (key1_plan_leg(route[kept - 1], qr, route + kept, capacity - kept, &following, is_clear)) {
            *count = kept + following;
            return true;
        }
    } while (--kept);
    return false;
}
