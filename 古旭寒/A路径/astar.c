#include "astar.h"

#include <string.h>

#define ASTAR_NONE UINT16_MAX

static int grid_valid(const AStarGrid *grid)
{
    return grid != NULL && grid->cells != NULL &&
           grid->width > 0 && grid->height > 0 &&
           grid->width <= ASTAR_MAX_WIDTH && grid->height <= ASTAR_MAX_HEIGHT &&
           grid->cell_count >= (size_t)grid->width * grid->height;
}

static uint16_t point_id(AStarPoint point, uint16_t width)
{
    return (uint16_t)((size_t)point.y * width + point.x);
}

static uint32_t heuristic(const AStarWorkspace *work, uint16_t id)
{
    int dx = (int)(id % work->width) - (int)work->goal.x;
    int dy = (int)(id / work->width) - (int)work->goal.y;
    uint32_t small;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    if (!work->diagonal) return 10U * (uint32_t)(dx + dy);
    small = (uint32_t)(dx < dy ? dx : dy);
    /* Octile distance matches the 10/14 movement costs. */
    return 10U * (uint32_t)(dx + dy) - 6U * small;
}

static int heap_less(const AStarWorkspace *work, uint16_t a, uint16_t b)
{
    uint32_t ha = heuristic(work, a);
    uint32_t hb = heuristic(work, b);
    uint32_t fa = work->g[a] + ha;
    uint32_t fb = work->g[b] + hb;
    if (fa != fb) return fa < fb;
    if (ha != hb) return ha < hb;
    return a < b; /* Deterministic tie breaking. */
}

static void heap_swap(AStarWorkspace *work, uint16_t a, uint16_t b)
{
    uint16_t tmp = work->heap[a];
    work->heap[a] = work->heap[b];
    work->heap[b] = tmp;
    work->heap_pos[work->heap[a]] = a;
    work->heap_pos[work->heap[b]] = b;
}

static void heap_up(AStarWorkspace *work, uint16_t pos)
{
    while (pos > 0) {
        uint16_t parent = (uint16_t)((pos - 1U) / 2U);
        if (!heap_less(work, work->heap[pos], work->heap[parent])) break;
        heap_swap(work, pos, parent);
        pos = parent;
    }
}

static void heap_push(AStarWorkspace *work, uint16_t id)
{
    uint16_t pos = work->heap_count++;
    work->heap[pos] = id;
    work->heap_pos[id] = pos;
    heap_up(work, pos);
}

static uint16_t heap_pop(AStarWorkspace *work)
{
    uint16_t id = work->heap[0];
    uint16_t pos = 0;
    --work->heap_count;
    work->heap_pos[id] = ASTAR_NONE;
    if (work->heap_count == 0) return id;

    work->heap[0] = work->heap[work->heap_count];
    work->heap_pos[work->heap[0]] = 0;
    for (;;) {
        size_t left = 2U * (size_t)pos + 1U;
        size_t right = left + 1U;
        uint16_t best;
        if (left >= work->heap_count) break;
        best = (uint16_t)left;
        if (right < work->heap_count &&
            heap_less(work, work->heap[right], work->heap[left])) {
            best = (uint16_t)right;
        }
        if (!heap_less(work, work->heap[best], work->heap[pos])) break;
        heap_swap(work, pos, best);
        pos = best;
    }
    return id;
}

AStarStatus astar_plan(const AStarGrid *grid,
                      AStarPoint start,
                      AStarPoint goal,
                      const AStarOptions *options,
                      AStarWorkspace *work,
                      AStarPoint *path,
                      size_t path_capacity,
                      AStarResult *result)
{
    static const int8_t dx[8] = {1, 0, -1, 0, 1, -1, -1, 1};
    static const int8_t dy[8] = {0, 1, 0, -1, 1, 1, -1, -1};
    uint16_t start_id;
    uint16_t goal_id;
    size_t count;
    size_t i;
    unsigned int directions;
    uint32_t max_expansions = options != NULL ? options->max_expansions : 0;

    if (result == NULL) return ASTAR_INVALID_ARGUMENT;
    memset(result, 0, sizeof(*result));
    if (!grid_valid(grid) || work == NULL ||
        (path == NULL && path_capacity != 0) ||
        (options != NULL && options->allow_diagonal > 1) ||
        start.x >= grid->width || start.y >= grid->height ||
        goal.x >= grid->width || goal.y >= grid->height) {
        return ASTAR_INVALID_ARGUMENT;
    }

    start_id = point_id(start, grid->width);
    goal_id = point_id(goal, grid->width);
    if (grid->cells[start_id] != 0) return ASTAR_START_BLOCKED;
    if (grid->cells[goal_id] != 0) return ASTAR_GOAL_BLOCKED;

    count = (size_t)grid->width * grid->height;
    work->heap_count = 0;
    work->width = grid->width;
    work->goal = goal;
    work->diagonal = options != NULL ? options->allow_diagonal : 0;
    directions = work->diagonal ? 8U : 4U;
    for (i = 0; i < count; ++i) {
        work->g[i] = UINT32_MAX;
        work->parent[i] = ASTAR_NONE;
        work->heap_pos[i] = ASTAR_NONE;
        work->closed[i] = 0;
    }
    work->g[start_id] = 0;
    heap_push(work, start_id);

    while (work->heap_count > 0) {
        uint16_t current = work->heap[0];
        int x;
        int y;
        unsigned int direction;

        /* Goal checking does not expand another node. */
        if (current == goal_id) {
            uint16_t node = goal_id;
            size_t length = 1;
            while (node != start_id) {
                node = work->parent[node];
                ++length;
            }
            result->path_length = length;
            result->path_cost = work->g[goal_id];
            if (path == NULL || path_capacity < length) {
                return ASTAR_PATH_BUFFER_TOO_SMALL;
            }
            node = goal_id;
            for (i = length; i > 0; --i) {
                path[i - 1].x = (uint16_t)(node % grid->width);
                path[i - 1].y = (uint16_t)(node / grid->width);
                if (i > 1) node = work->parent[node];
            }
            return ASTAR_OK;
        }
        if (max_expansions != 0 && result->expanded_nodes >= max_expansions) {
            return ASTAR_SEARCH_LIMIT;
        }
        current = heap_pop(work);
        work->closed[current] = 1;
        ++result->expanded_nodes;
        x = current % grid->width;
        y = current / grid->width;

        for (direction = 0; direction < directions; ++direction) {
            int nx = x + dx[direction];
            int ny = y + dy[direction];
            uint16_t next;
            uint32_t tentative;
            if (nx < 0 || ny < 0 || nx >= grid->width || ny >= grid->height) continue;
            next = (uint16_t)((size_t)ny * grid->width + (unsigned int)nx);
            if (grid->cells[next] != 0 || work->closed[next]) continue;
            if (direction >= 4 &&
                (grid->cells[(size_t)y * grid->width + (unsigned int)nx] != 0 ||
                 grid->cells[(size_t)ny * grid->width + (unsigned int)x] != 0)) {
                continue;
            }
            tentative = work->g[current] + (direction < 4 ? 10U : 14U);
            if (tentative >= work->g[next]) continue;
            work->g[next] = tentative;
            work->parent[next] = current;
            if (work->heap_pos[next] == ASTAR_NONE) {
                heap_push(work, next);
            } else {
                heap_up(work, work->heap_pos[next]);
            }
        }
    }
    return ASTAR_NO_PATH;
}

AStarStatus astar_inflate_obstacles(const AStarGrid *source,
                                   uint8_t *destination,
                                   size_t destination_capacity,
                                   uint16_t radius_cells)
{
    size_t count;
    uintptr_t source_address;
    uintptr_t destination_address;
    int x;
    int y;
    int radius = radius_cells;
    if (!grid_valid(source) || destination == NULL) return ASTAR_INVALID_ARGUMENT;
    count = (size_t)source->width * source->height;
    if (destination_capacity < count) return ASTAR_INVALID_ARGUMENT;
    source_address = (uintptr_t)source->cells;
    destination_address = (uintptr_t)destination;
    if ((source_address <= destination_address &&
         destination_address - source_address < count) ||
        (source_address > destination_address &&
         source_address - destination_address < count)) {
        return ASTAR_INVALID_ARGUMENT;
    }

    memset(destination, 0, count);
    for (y = 0; y < source->height; ++y) {
        for (x = 0; x < source->width; ++x) {
            if (x < radius || y < radius ||
                (int)source->width - 1 - x < radius ||
                (int)source->height - 1 - y < radius) {
                destination[(size_t)y * source->width + (unsigned int)x] = 1;
            }
            if (source->cells[(size_t)y * source->width + (unsigned int)x] != 0) {
                int x0 = x > radius ? x - radius : 0;
                int y0 = y > radius ? y - radius : 0;
                int x1 = x + radius < source->width ? x + radius : source->width - 1;
                int y1 = y + radius < source->height ? y + radius : source->height - 1;
                int yy;
                for (yy = y0; yy <= y1; ++yy) {
                    memset(destination + (size_t)yy * source->width + (unsigned int)x0,
                           1, (size_t)(x1 - x0 + 1));
                }
            }
        }
    }
    return ASTAR_OK;
}

const char *astar_status_string(AStarStatus status)
{
    switch (status) {
    case ASTAR_OK: return "OK";
    case ASTAR_INVALID_ARGUMENT: return "INVALID_ARGUMENT";
    case ASTAR_START_BLOCKED: return "START_BLOCKED";
    case ASTAR_GOAL_BLOCKED: return "GOAL_BLOCKED";
    case ASTAR_NO_PATH: return "NO_PATH";
    case ASTAR_PATH_BUFFER_TOO_SMALL: return "PATH_BUFFER_TOO_SMALL";
    case ASTAR_SEARCH_LIMIT: return "SEARCH_LIMIT";
    default: return "UNKNOWN_STATUS";
    }
}
