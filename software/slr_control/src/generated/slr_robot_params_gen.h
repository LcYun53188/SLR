/*
 * AUTO-GENERATED FILE -- DO NOT EDIT MANUALLY.
 * Generator: software/slr_sim/generate_control_params.py
 * Sources:
 *   - slr_description/config/export_data.json (sha256: cec711d93746)
 *   - slr_description/mjcf/slr_robot.xml      (sha256: f7b42ed4a6ff)
 */

#ifndef SLR_INTERNAL_ROBOT_PARAMS_GEN_H
#define SLR_INTERNAL_ROBOT_PARAMS_GEN_H

/* Lumped chassis + gimbal physical parameters (SI units) */
#define SLR_GEN_BODY_MASS_KG            (3.183967)
#define SLR_GEN_HALF_BODY_MASS_KG       (1.591983)
#define SLR_GEN_BODY_IYY_KG_M2          (0.015987)
#define SLR_GEN_BODY_IYY_HALF_KG_M2     (0.007994)
#define SLR_GEN_BODY_IZZ_KG_M2          (0.016207)
#define SLR_GEN_BODY_COM_X_M            (-0.001881)
#define SLR_GEN_BODY_COM_Z_M            (-0.013283)

/* Single leg & wheel physical parameters (SI units) */
#define SLR_GEN_LEG_MASS_KG             (0.311507)
#define SLR_GEN_LEG_IYY_KG_M2           (0.002442)
#define SLR_GEN_WHEEL_MASS_KG           (0.169510)
#define SLR_GEN_WHEEL_RADIUS_M          (0.041997)
#define SLR_GEN_WHEEL_TRACK_M           (0.243299)
#define SLR_GEN_WHEEL_INERTIA_EFF_KG_M2 (0.000536)
#define SLR_GEN_WHEEL_DAMPING_NMS       (0.010000)

/* Gimbal pitch_link physical parameters (SI units) */
#define SLR_GEN_GIMBAL_PITCH_MASS_KG    (0.136052)
#define SLR_GEN_GIMBAL_PITCH_COM_X_M    (+0.024776)
#define SLR_GEN_GIMBAL_PITCH_COM_Z_M    (-0.006442)
#define SLR_GEN_GIMBAL_YAW_DAMPING_NMS  (0.010000)
#define SLR_GEN_GIMBAL_PITCH_MIN_RAD    (-0.600000)
#define SLR_GEN_GIMBAL_PITCH_MAX_RAD    (+0.260000)

/* Mechanical knee joint stop limits [rad] */
#define SLR_GEN_KNEE_MIN_RAD            (-0.750000)
#define SLR_GEN_KNEE_MAX_RAD            (+0.440000)

/* Closed-loop sagittal (X-Z) linkage geometry relative to hip pivot O [m] */
#define SLR_GEN_P_LEV0_X                (-0.034345)
#define SLR_GEN_P_LEV0_Z                (-0.034948)
#define SLR_GEN_P_LS0_X                 (+0.034086)
#define SLR_GEN_P_LS0_Z                 (-0.035201)
#define SLR_GEN_E1_0_X                  (-0.000307)
#define SLR_GEN_E1_0_Z                  (-0.083139)
#define SLR_GEN_R_OK_X                  (-0.075700)
#define SLR_GEN_R_OK_Z                  (-0.077029)
#define SLR_GEN_R_KW_X                  (+0.073269)
#define SLR_GEN_R_KW_Z                  (-0.103734)

#endif /* SLR_INTERNAL_ROBOT_PARAMS_GEN_H */
