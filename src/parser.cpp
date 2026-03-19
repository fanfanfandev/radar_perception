#include <sensor_msgs/PointCloud2.h>
#include "radar_structs.h"
#include <vector>
#include <cstring>

void parseCloud(const sensor_msgs::PointCloud2& msg,
                std::vector<RadarPoint>& points)
{
    points.clear();
    const uint8_t* ptr = msg.data.data();

    for (size_t i = 0; i < msg.width; i++) {
        RadarPoint p;

        memcpy(&p.x, ptr + 0, 4);
        memcpy(&p.y, ptr + 4, 4);
        memcpy(&p.z, ptr + 8, 4);
        memcpy(&p.abs_v, ptr + 16, 4);
        memcpy(&p.range, ptr + 20, 4);
        memcpy(&p.velocity, ptr + 24, 4);
        memcpy(&p.azimuth, ptr + 28, 4);
        memcpy(&p.elevation, ptr + 32, 4);
        memcpy(&p.snr, ptr + 36, 4);
        memcpy(&p.rcs, ptr + 40, 4);
        memcpy(&p.power, ptr + 44, 4);

        memcpy(&p.att_e_det_ambig_state, ptr + 48, 2);
        memcpy(&p.att_e_det_motion_pat, ptr + 50, 2);
        memcpy(&p.att_obj_same_rv, ptr + 52, 2);
        memcpy(&p.att_peak, ptr + 54, 2);

        memcpy(&p.vel_amb_fac, ptr + 56, 2);
        memcpy(&p.det_conf, ptr + 58, 2);
        memcpy(&p.assoc_trk_id, ptr + 60, 2);
        memcpy(&p.det_valid, ptr + 62, 2);

        memcpy(&p.q, ptr + 64, 4);
        memcpy(&p.sin_azim_snr_lin, ptr + 68, 2);
        memcpy(&p.range_idx, ptr + 70, 2);
        memcpy(&p.azim_idx, ptr + 72, 2);
        memcpy(&p.doppler_idx, ptr + 74, 2);
        memcpy(&p.strategy_flg, ptr + 76, 2);
        memcpy(&p.dbf_power, ptr + 80, 4);
        memcpy(&p.sub_band_idx, ptr + 84, 2);

        points.push_back(p);
        ptr += msg.point_step;
    }
}

