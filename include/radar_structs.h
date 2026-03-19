#pragma once
#include <cstdint>

// 单个毫米波点目标的解析结果。
// 这些字段与 parser.cpp 中的字节布局一一对应，是后续统计、显示和速度估计的基础。
struct RadarPoint {
    float x, y, z;              // 目标在雷达坐标系下的位置，单位 m。
    float abs_v;                // 目标绝对速度模值，单位 m/s。
    float range;                // 雷达到目标的径向距离，单位 m。
    float velocity;             // 目标径向速度，沿视线方向，单位 m/s。
    float azimuth;              // 方位角，通常以 rad 表示；若上游给的是 deg，后续会在使用时转换。
    float elevation;            // 俯仰角，通常以 rad 表示；若上游给的是 deg，后续会在使用时转换。
    float snr;                  // 信噪比，数值越大表示检测质量通常越好。
    float rcs;                  // 雷达散射截面积 Radar Cross Section，表征目标反射强弱。
    float power;                // 回波功率或检测功率，具体量纲依赖上游雷达定义。

    uint16_t att_e_det_ambig_state; // 速度或检测模糊状态标志。
    uint16_t att_e_det_motion_pat;  // 目标运动模式标志。
    uint16_t att_obj_same_rv;       // 是否与其他目标具有相同径向速度的标志。
    uint16_t att_peak;              // 峰值属性或峰值标记。

    int16_t vel_amb_fac;        // 速度解模糊因子，反映多普勒模糊修正情况。
    uint16_t det_conf;          // 检测置信度，数值越大通常表示目标越可信。
    uint16_t assoc_trk_id;      // 关联到的轨迹 ID，没有关联时通常为默认值。
    uint16_t det_valid;         // 检测有效标志，非 0 表示该点可作为有效检测使用。

    float q;                    // 质量指标或内部评分，具体含义依赖雷达协议定义。
    uint16_t sin_azim_snr_lin;  // 与方位角相关的线性 SNR 派生量。
    uint16_t range_idx;         // 距离维离散索引。
    uint16_t azim_idx;          // 方位维离散索引。
    uint16_t doppler_idx;       // 多普勒维离散索引。
    uint16_t strategy_flg;      // 检测/聚类/输出策略标志位。
    float dbf_power;            // 数字波束形成后的功率值。
    uint16_t sub_band_idx;      // 子带索引，用于标识该点来源的频带或子通道。
};
