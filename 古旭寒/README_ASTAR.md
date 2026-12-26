# 楚河寻宝 A* 路径规划函数说明

## 1. 简介

A* 是一种带方向估计的最短路径算法，可以在二维栅格地图中搜索起点到目标点的可行路线。

在楚河寻宝项目中，视觉和定位程序负责建立棋盘地图，A* 根据棋子障碍物规划到信标或将帅位置的路线，底盘控制程序再跟踪这条路线。

A* 模块只负责找路，不负责摄像头识别、车辆定位、电机 PWM、信标识别或底盘控制。

## 2. A* 算法原理

A* 为每个待搜索的地图格子计算一个评价值：

```text
f(n) = g(n) + h(n)
```

- `g(n)`：从起点走到当前格子的实际代价；
- `h(n)`：当前格子到目标点的估计代价；
- `f(n)`：经过当前格子的总估计代价。

算法每次选择 `f(n)` 最小的格子继续搜索。它既考虑已经走过的距离，也考虑距离目标还有多远，因此比单纯的广度优先搜索更快找到目标方向上的路线。

算法会记录每个格子的父节点。找到目标后，从目标沿父节点反向回溯，就可以得到从起点到目标的完整路径。

当前实现支持：

- 四向搜索：只能上、下、左、右移动；
- 八向搜索：允许斜向移动，但禁止从两个障碍物的角落斜穿；
- 固定数组工作区：不使用 `malloc`，适合在 2K0301 上运行；
- 障碍物膨胀：按照车体尺寸和定位误差扩大障碍区域。

直行一步的代价为 10，斜行一步的代价为 14。A* 返回的是地图栅格点，不是电机 PWM 指令。

## 3. 文件位置

实际接入龙邱工程时只需要以下两个文件：

```text
User/astar.c
User/inc/astar.h
```

龙邱工程的 CMake 会自动编译 `User` 目录中的 `.c` 文件，并将 `User/inc` 加入头文件搜索路径。

在自己的 `.c` 或 `.cpp` 文件中引用：

```c
#include "astar.h"
```

## 4. 地图格式

地图使用一维数组保存二维栅格：

```c
cells[y * width + x]
```

- `0`：允许通行；
- 非 `0`：禁止通行；
- `x`：从地图左侧向右增加；
- `y`：从地图上侧向下增加。

没有观测清楚的区域建议设置为非 `0`，避免车辆规划到未知区域。

例如每格 50 mm、地图大小为 40×40：

```c
#define MAP_WIDTH  40
#define MAP_HEIGHT 40

static uint8_t map_cells[MAP_WIDTH * MAP_HEIGHT];
```

地图原点、坐标方向和格子尺寸必须与视觉、定位和底盘控制程序保持一致。

## 5. 基本使用方法

```c
#include "astar.h"

static AStarWorkspace planner;
static AStarPoint path[ASTAR_MAX_NODES];
static uint8_t map_cells[40 * 40];

void plan_route(void)
{
    AStarGrid grid = {
        map_cells,
        40,
        40,
        sizeof(map_cells)
    };

    AStarOptions options = {
        1,      /* 1=八向搜索，0=四向搜索 */
        0       /* 0=不限制搜索节点数 */
    };

    AStarPoint start = {3, 3};
    AStarPoint goal  = {36, 20};
    AStarResult result;

    AStarStatus status = astar_plan(
        &grid,
        start,
        goal,
        &options,
        &planner,
        path,
        ASTAR_MAX_NODES,
        &result
    );

    if (status == ASTAR_OK) {
        /*
         * path[0] 到 path[result.path_length - 1]
         * 是规划结果，包含起点和终点。
         * 应换算为实际毫米坐标后交给底盘路径跟踪器。
         */
    } else {
        /* 规划失败时停车，更新地图或目标后重新规划。 */
    }
}
```

## 6. 楚河寻宝中的使用流程

```text
视觉识别棋子、信标和棋盘边界
            ↓
转换到统一的地图坐标
            ↓
把棋子、边界和未知区域标记为障碍
            ↓
根据车体大小扩大障碍区域
            ↓
把车辆当前位置设为 start
            ↓
把目标信标或将帅位置设为 goal
            ↓
调用 astar_plan()
            ↓
把 path 路点交给底盘控制器跟踪
```

如果运行过程中发现棋子位置变化、定位失效、目标识别不可靠或路线被阻挡，应先停车，更新地图后重新调用 A*。不能继续执行旧路径。

## 7. 障碍物膨胀

车辆不是一个地图上的点。为了避免车身擦碰棋子，可以先调用：

```c
AStarStatus astar_inflate_obstacles(
    const AStarGrid *source,
    uint8_t *destination,
    size_t destination_capacity,
    uint16_t radius_cells
);
```

输入和输出必须使用不同数组：

```c
static uint8_t raw_map[40 * 40];
static uint8_t safe_map[40 * 40];

AStarGrid raw = {raw_map, 40, 40, sizeof(raw_map)};
astar_inflate_obstacles(&raw, safe_map, sizeof(safe_map), 2);

AStarGrid safe = {safe_map, 40, 40, sizeof(safe_map)};
```

`radius_cells` 应根据车体外接半径、定位误差和地图分辨率实测确定。过大会导致无路，过小可能碰撞。

## 8. 返回值

| 返回值 | 含义 |
|---|---|
| `ASTAR_OK` | 找到有效路径 |
| `ASTAR_INVALID_ARGUMENT` | 参数、地图尺寸或缓冲区错误 |
| `ASTAR_START_BLOCKED` | 起点是障碍物 |
| `ASTAR_GOAL_BLOCKED` | 目标点是障碍物 |
| `ASTAR_NO_PATH` | 不存在可行路径 |
| `ASTAR_PATH_BUFFER_TOO_SMALL` | 路径数组空间不足 |
| `ASTAR_SEARCH_LIMIT` | 达到最大搜索节点数 |

规划失败时建议停车、重新获取视觉信息、更新地图后再次规划。

## 9. 夺宝阶段的规则边界

夺宝阶段“不能连续通过两个未点亮信标”属于比赛任务状态机逻辑，不由 A* 自动处理。

任务状态机需要记录暗灯经过次数，并在规划前把违规路线标成不可行，或者在更高层规划状态中加入“已经连续经过几个暗灯”的信息。

## 10. 内存和注意事项

默认地图最大为 80×80，`AStarWorkspace` 约占 70 KB。请将工作区和路径数组定义为 `static` 或放到堆中，不要放入空间较小的线程栈。

同一个 `AStarWorkspace` 不能被多个线程同时使用。搜索期间地图不能被其他线程修改。

如果修改 `ASTAR_MAX_WIDTH` 或 `ASTAR_MAX_HEIGHT`，编译 `astar.c` 和所有包含 `astar.h` 的文件时必须使用相同配置。

A* 找到路线不等于车辆已经能够安全行驶。路径还需要经过坐标换算、拐角处理、减速和底盘闭环跟踪，并在实车上验证棋子安全距离和定位误差。
