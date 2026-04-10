#ifndef RCG2_UR5_CONSTANTS_H
#define RCG2_UR5_CONSTANTS_H

#include "rbd_types.h"

namespace ur5 {
namespace rcg2 {

struct ModelConstants {
    static constexpr Scalar shoulder_mass{3.7};
    static constexpr Scalar shoulder_comy{0.00193};
    static constexpr Scalar shoulder_comz{-0.02561};
    static constexpr Scalar shoulder_ixx{0.01271};
    static constexpr Scalar shoulder_iyy{0.01269};
    static constexpr Scalar shoulder_izz{0.00667};
    static constexpr Scalar shoulder_iyz{-0.00018};
    static constexpr Scalar upper_arm_mass{8.393};
    static constexpr Scalar upper_arm_comy{-0.0242};
    static constexpr Scalar upper_arm_comz{0.2125};
    static constexpr Scalar upper_arm_ixx{0.60937};
    static constexpr Scalar upper_arm_iyy{0.60445};
    static constexpr Scalar upper_arm_izz{0.01715};
    static constexpr Scalar upper_arm_iyz{-0.04316};
    static constexpr Scalar forearm_mass{2.275};
    static constexpr Scalar forearm_comy{0.0265};
    static constexpr Scalar forearm_comz{0.11993};
    static constexpr Scalar forearm_ixx{0.08263};
    static constexpr Scalar forearm_iyy{0.08103};
    static constexpr Scalar forearm_izz{0.00342};
    static constexpr Scalar forearm_iyz{0.00723};
    static constexpr Scalar wrist_1_mass{1.219};
    static constexpr Scalar wrist_1_comy{0.11095};
    static constexpr Scalar wrist_1_comz{0.01634};
    static constexpr Scalar wrist_1_ixx{0.01741};
    static constexpr Scalar wrist_1_iyy{0.00241};
    static constexpr Scalar wrist_1_izz{0.01624};
    static constexpr Scalar wrist_1_iyz{0.00221};
    static constexpr Scalar wrist_2_mass{1.219};
    static constexpr Scalar wrist_2_comy{0.0018};
    static constexpr Scalar wrist_2_comz{0.11099};
    static constexpr Scalar wrist_2_ixx{0.0171};
    static constexpr Scalar wrist_2_iyy{0.0171};
    static constexpr Scalar wrist_2_izz{0.00124};
    static constexpr Scalar wrist_2_iyz{0.00024};
    static constexpr Scalar wrist_3_mass{0.1879};
    static constexpr Scalar wrist_3_comy{0.00116};
    static constexpr Scalar wrist_3_ixx{0.00032};
    static constexpr Scalar wrist_3_iyy{0.00032};
    static constexpr Scalar wrist_3_izz{0.00019};
    static constexpr Scalar shoulder_pan_tz{0.089159};
    static constexpr Scalar shoulder_lift_tx{0.13585};
    static constexpr Scalar elbow_tx{0.425};
    static constexpr Scalar elbow_tz{-0.1197};
    static constexpr Scalar wr1_tx{0.39225};
    static constexpr Scalar wr1_tz{0.09315};
    static constexpr Scalar wr2_tx{0.09475};
    static constexpr Scalar wr3_tx{0.0825};
};

}
}


#endif
