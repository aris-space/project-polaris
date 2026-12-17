# Vehicle heading from two GNSS antennas (dual_gnss_heading, ekf_localization_pkg).
# Baseline rear antenna (receiver 1, gnss_link) -> front antenna (receiver 2, gnss_link_2), both RTK FIXED,
# epochs paired by GPS time of week; minus the baseline's yaw in base_link (from the two static TFs).
std_msgs/Header header        # stamp = receive time of the later of the two epochs; frame_id = base_link

bool valid                    # false: see reason; the other fields may be partly filled
string reason                 # why not valid ("" when valid)

uint32 itow                   # ms, GPS time of week of the paired epoch
float64 yaw_enu_rad           # vehicle yaw, ENU (0 = East, counter-clockwise positive), wrapped to (-pi, pi]
float64 heading_compass_deg   # same as compass heading (0 = North, clockwise), [0, 360)
float64 sigma_deg             # 1-sigma estimate: sqrt(h_acc_rear^2 + h_acc_front^2) / baseline
float64 baseline_m            # measured horizontal antenna distance
float64 baseline_expected_m   # horizontal antenna distance from the TFs
float64 baseline_yaw_body_deg # yaw of rear -> front in base_link (from the TFs), subtracted from the bearing
uint8 carr_soln_rear          # 0 none, 1 float, 2 fixed (UBX-NAV-PVT carrSoln)
uint8 carr_soln_front
