#ifndef __ROUTE_TABLE_H
#define __ROUTE_TABLE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 离线路径点表接口
 *
 * 点表单点格式（与外部生成器约定一致）：{vx, vy, x, y, yaw}
 *   vx/vy : 目标速度（世界系，mm/s），首点/末点必须为 0
 *   x/y   : 目标世界坐标（mm）
 *   yaw   : 目标朝向（rad）
 *
 * 接入时单位统一换算：mm -> m、mm/s -> m/s（除以 1000）。
 * 坐标系：x 正前、y 正左、yaw 逆时针正（与雷达/里程计一致）。
 * ============================================================================
 */

/* 点表文件生成器使用的结构体（匹配 TR_route_XX.c 里的初始化写法，字段顺序勿改） */
typedef struct {
    float (*pts)[5];   /* 点表数组指针，每点 5 个 float */
    float px;          /* 运行时状态占位（mm） */
    float py;          /* 运行时状态占位（mm） */
    float pyaw;        /* 运行时状态占位（rad） */
    float pvx;         /* 运行时状态占位（mm/s） */
    float pvy;         /* 运行时状态占位（mm/s） */
} Pos_control_t;

/* ==================== 点表注册（后续加新点表在此追加） ==================== */
extern float TR_route_01_seg01[][5];
#define TR_ROUTE_01_SEG01_NUM  45u

extern float TR_route_01_seg02[][5];
#define TR_ROUTE_01_SEG02_NUM  19u

extern float TR_route_01_seg03[][5];
#define TR_ROUTE_01_SEG03_NUM  19u

extern float TR_route_01_seg04[][5];
#define TR_ROUTE_01_SEG04_NUM  48u

#ifdef __cplusplus
}
#endif

#endif /* __ROUTE_TABLE_H */
