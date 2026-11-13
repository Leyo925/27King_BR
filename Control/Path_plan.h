#ifndef __PATH_PLAN_H
#define __PATH_PLAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 路径规划模块（骨架）
 *
 * 本模块只负责「路径点容器 + 顺序遍历」，不实现 B 样条生成。
 * 路径点由外部 B 样条规划软件导出后，填入 PathPoint 数组交给 Path_Init()。
 *
 * 坐标：世界系，单位米 / 弧度，与雷达位姿一致。
 * ============================================================================
 */

/* 路径点：外部 B 样条软件导出 */
typedef struct {
    float x;      /* 世界坐标 x (m) */
    float y;      /* 世界坐标 y (m) */
    float yaw;    /* 目标朝向 (rad)，模式二（不约束朝向）使用；模式一忽略 */
} PathPoint;

/* 路径容器 */
typedef struct {
    PathPoint *pts;   /* 点数组（外部填入） */
    uint16_t  num;    /* 点数 */
    uint16_t  idx;    /* 当前正在前往的目标点下标 */
} Path_t;

/* 初始化：绑定点数组，idx 归 0 */
void        Path_Init   (Path_t *p, PathPoint *pts, uint16_t num);

/* 是否已走到最后一个目标点（没有下一段） */
uint8_t     Path_IsEnd  (const Path_t *p);

/* 当前目标点指针（NULL 表示路径为空/未初始化） */
PathPoint  *Path_Current(Path_t *p);

/* 推进到下一个目标点，返回 1=推进成功（还有下一段），0=已是最后一个点 */
uint8_t     Path_Advance(Path_t *p);

#ifdef __cplusplus
}
#endif

#endif /* __PATH_PLAN_H */
