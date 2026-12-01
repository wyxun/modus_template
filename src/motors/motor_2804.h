/**
 * @file motor_2804.h
 * @brief 2804 motor physical parameters.
 * @author wyxun
 * @date 2026-10-25
 */
#ifndef MFOC_MOTOR_2804_H
#define MFOC_MOTOR_2804_H

/* 电机物理参数，按 mfoc_motor_params_t 的字段顺序填写。 */
/* 电机极对数；用于电角速度和机械角速度之间的换算。 */
#define MFOC_MOTOR_POLE_PAIRS              7U

/* 电机相电阻 Rs，单位 Ω；模型参数使用相值。 */
#define MFOC_MOTOR_RESISTANCE_OHM          2.55f

/* d 轴电感 Ld，单位 H；当前等电感模型取与 Lq 相同。 */
#define MFOC_MOTOR_LD_HENRY                0.00086f

/* q 轴电感 Lq，单位 H；当前等电感起始模型，尚未单独辨识。 */
#define MFOC_MOTOR_LQ_HENRY                0.00086f

/* 永磁体磁链，单位 Wb。 */
#define MFOC_MOTOR_FLUX_WEBER              0.0035f

/* 转子转动惯量，单位 kg·m²；3700 g·mm² = 3.7e-6 kg·m²。 */
#define MFOC_MOTOR_INERTIA_KGM2            0.0000037f

#endif
