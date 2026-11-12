#ifndef CONTROL_UNITS_H
#define CONTROL_UNITS_H

/* 控制内部：rad、rad/s、s；协议/显示边界才使用这些换算。 */
#define CONTROL_PI 3.14159265358979323846f
#define CONTROL_TWO_PI (2.0f * CONTROL_PI)
#define DEG_TO_RAD (CONTROL_PI / 180.0f)
#define RAD_TO_DEG (180.0f / CONTROL_PI)
#define RPM_TO_RAD_S (CONTROL_TWO_PI / 60.0f)
#define RAD_S_TO_RPM (60.0f / CONTROL_TWO_PI)

#endif
