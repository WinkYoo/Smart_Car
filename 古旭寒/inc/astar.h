#ifndef CHUHE_ASTAR_H
#define CHUHE_ASTAR_H

#include <stddef.h>
#include <stdint.h>

/* 所有使用本头文件的编译单元必须采用相同配置。80x80 对应 5cm 网格的 4m 场地。 */
#ifndef ASTAR_MAX_WIDTH
#define ASTAR_MAX_WIDTH 80
#endif
#ifndef ASTAR_MAX_HEIGHT
#define ASTAR_MAX_HEIGHT 80
#endif
#define ASTAR_MAX_NODES (ASTAR_MAX_WIDTH * ASTAR_MAX_HEIGHT)

#if ASTAR_MAX_WIDTH < 1 || ASTAR_MAX_HEIGHT < 1 || ASTAR_MAX_NODES > 65534
#error "A* grid capacity must be between 1 and 65534 nodes"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ASTAR_OK = 0,
    ASTAR_INVALID_ARGUMENT,
    ASTAR_START_BLOCKED,
    ASTAR_GOAL_BLOCKED,
    ASTAR_NO_PATH,
    ASTAR_PATH_BUFFER_TOO_SMALL,
    ASTAR_SEARCH_LIMIT
} AStarStatus;

typedef struct {
    uint16_t x;  /* 列号，向地图右侧增加 */
    uint16_t y;  /* 行号，向地图下侧增加；与世界坐标转换由调用者统一 */
} AStarPoint;

typedef struct {
    /* 连续行优先数组：cells[y * width + x]。0=可走，其余值全部禁行。 */
    const uint8_t *cells;
    uint16_t width;
    uint16_t height;
    size_t cell_count;  /* cells 实际可读取的元素个数，至少 width*height */
} AStarGrid;

typedef struct {
    uint8_t allow_diagonal;  /* 0=四向，1=八向；八向始终禁止斜穿障碍角 */
    uint32_t max_expansions; /* 最大展开节点数，0=完整搜索；不是毫秒超时 */
} AStarOptions;

typedef struct {
    size_t path_length;      /* OK 时为有效长度；BUFFER_TOO_SMALL 时为所需长度 */
    uint32_t path_cost;      /* 直行一步=10，斜行一步=14；不是毫米或时间 */
    uint32_t expanded_nodes;
} AStarResult;

/*
 * 调用者持有工作区：无 malloc、递归或全局可变状态。建议定义为 static。
 * 同一工作区不能并发使用；不同工作区可以。地图在搜索期间必须保持不变。
 * 以下字段是算法内部实现细节，调用前不必初始化，也不应由外部修改。
 */
typedef struct {
    uint32_t g[ASTAR_MAX_NODES];
    uint16_t parent[ASTAR_MAX_NODES];
    uint16_t heap[ASTAR_MAX_NODES];
    uint16_t heap_pos[ASTAR_MAX_NODES];
    uint8_t closed[ASTAR_MAX_NODES];
    uint16_t heap_count;
    uint16_t width;
    AStarPoint goal;
    uint8_t diagonal;
} AStarWorkspace;

/*
 * 规划一段起点到终点的最短栅格路径，结果包含起点和终点。
 * options=NULL 表示四向、完整搜索。
 * path_capacity 是 AStarPoint 元素数，不是字节数。
 * path=NULL 且 path_capacity=0 可查询长度，将返回 PATH_BUFFER_TOO_SMALL。
 * 只有 ASTAR_OK 时才写 path；其他状态不会写入或提供可执行的局部路径。
 * 路径缓冲区、工作区和地图的存储不得相互重叠。
 * 本函数只做几何规划，不发 PWM，不识别信标，不维护暗灯经过次数。
 */
AStarStatus astar_plan(const AStarGrid *grid,
                      AStarPoint start,
                      AStarPoint goal,
                      const AStarOptions *options,
                      AStarWorkspace *workspace,
                      AStarPoint *path,
                      size_t path_capacity,
                      AStarResult *result);

/*
 * 将所有非零格子按正方形半径膨胀，同时封闭距地图外侧过近的边界格子。
 * 源图非零包含未知区，因此未知区也会被膨胀。输出统一为 0 或 1。
 * radius_cells 应考虑车体外接圆半径、定位误差和网格量化余量。
 * 使用独立目标数组；重叠缓冲区被拒绝。原图不变，避免重复膨胀。
 */
AStarStatus astar_inflate_obstacles(const AStarGrid *source,
                                   uint8_t *destination,
                                   size_t destination_capacity,
                                   uint16_t radius_cells);

const char *astar_status_string(AStarStatus status);

#ifdef __cplusplus
}
#endif

#endif /* CHUHE_ASTAR_H */
