#include "inertia_properties.h"


ur5::rcg2::InertiaProperties::InertiaProperties()
{
    com_shoulder = Vector3(0.0, ModelConstants::shoulder_comy, ModelConstants::shoulder_comz);
    tensor_shoulder.fill(
        ModelConstants::shoulder_mass,
        com_shoulder,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::shoulder_ixx,ModelConstants::shoulder_iyy,ModelConstants::shoulder_izz,0.0,0.0,ModelConstants::shoulder_iyz)
    );
    com_upper_arm = Vector3(0.0, ModelConstants::upper_arm_comy, ModelConstants::upper_arm_comz);
    tensor_upper_arm.fill(
        ModelConstants::upper_arm_mass,
        com_upper_arm,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::upper_arm_ixx,ModelConstants::upper_arm_iyy,ModelConstants::upper_arm_izz,0.0,0.0,ModelConstants::upper_arm_iyz)
    );
    com_forearm = Vector3(0.0, ModelConstants::forearm_comy, ModelConstants::forearm_comz);
    tensor_forearm.fill(
        ModelConstants::forearm_mass,
        com_forearm,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::forearm_ixx,ModelConstants::forearm_iyy,ModelConstants::forearm_izz,0.0,0.0,ModelConstants::forearm_iyz)
    );
    com_wrist_1 = Vector3(0.0, ModelConstants::wrist_1_comy, ModelConstants::wrist_1_comz);
    tensor_wrist_1.fill(
        ModelConstants::wrist_1_mass,
        com_wrist_1,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::wrist_1_ixx,ModelConstants::wrist_1_iyy,ModelConstants::wrist_1_izz,0.0,0.0,ModelConstants::wrist_1_iyz)
    );
    com_wrist_2 = Vector3(0.0, ModelConstants::wrist_2_comy, ModelConstants::wrist_2_comz);
    tensor_wrist_2.fill(
        ModelConstants::wrist_2_mass,
        com_wrist_2,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::wrist_2_ixx,ModelConstants::wrist_2_iyy,ModelConstants::wrist_2_izz,0.0,0.0,ModelConstants::wrist_2_iyz)
    );
    com_wrist_3 = Vector3(0.0, ModelConstants::wrist_3_comy, 0.0);
    tensor_wrist_3.fill(
        ModelConstants::wrist_3_mass,
        com_wrist_3,
        iit::rbd::Utils::buildInertiaTensor<Scalar>(ModelConstants::wrist_3_ixx,ModelConstants::wrist_3_iyy,ModelConstants::wrist_3_izz,0.0,0.0,0.0)
    );
}


void ur5::rcg2::InertiaProperties::updateParameters(const RuntimeInertiaParams& fresh)
{
    parameters = fresh;  // trivial bit-copy is fine
}

