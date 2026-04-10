#include "forward_dynamics.h"


// Initialization of static-const data

const typename ur5::rcg2::ForwardDynamics::ExtForces
ur5::rcg2::ForwardDynamics::zeroExtForces(Force::Zero());


ur5::rcg2::ForwardDynamics::ForwardDynamics(const InertiaProperties& inertia, Transforms& transforms) :
   ip(inertia), xt(transforms),
    IA_wrist_3(ip.getTensor_wrist_3())
{
    v_shoulder.setZero();
    c_shoulder.setZero();
    v_upper_arm.setZero();
    c_upper_arm.setZero();
    v_forearm.setZero();
    c_forearm.setZero();
    v_wrist_1.setZero();
    c_wrist_1.setZero();
    v_wrist_2.setZero();
    c_wrist_2.setZero();
    v_wrist_3.setZero();
    c_wrist_3.setZero();
    vcross.setZero();
    IaB.setZero(); //not really necessary, but avoids warning
}



void ur5::rcg2::ForwardDynamics::ForwardDynamics::fd(
    JState_t& qdd,
    const JState_t& qd, const JState_t& tau, const ExtForces& fext)
{
    using namespace iit::rbd;

    IA_shoulder = ip.getTensor_shoulder();
    p_shoulder = - fext[shoulder];
    IA_upper_arm = ip.getTensor_upper_arm();
    p_upper_arm = - fext[upper_arm];
    IA_forearm = ip.getTensor_forearm();
    p_forearm = - fext[forearm];
    IA_wrist_1 = ip.getTensor_wrist_1();
    p_wrist_1 = - fext[wrist_1];
    IA_wrist_2 = ip.getTensor_wrist_2();
    p_wrist_2 = - fext[wrist_2];
    p_wrist_3 = - fext[wrist_3];

// ---------------------- FIRST PASS ---------------------- //
// Note that, during the first pass, the articulated inertias are really
//  just the spatial inertia of the links (see assignments above).
//  Afterwards things change, and articulated inertias shall not be used
//  in functions which work specifically with spatial inertias.


    // + Link shoulder
    //  - The spatial velocity:
    v_shoulder(AZ) = qd(shoulder_pan);

    //  - The bias force term:
    p_shoulder += vxIv(qd(shoulder_pan), IA_shoulder);

    // + Link upper_arm
    //  - The spatial velocity:
    v_upper_arm = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder() * v_shoulder;
    v_upper_arm(AZ) += qd(shoulder_lift);

    //  - The velocity-product acceleration term:
    motionCrossProductMx<Scalar>(v_upper_arm, vcross);
    c_upper_arm = vcross.col(AZ) * qd(shoulder_lift);

    //  - The bias force term:
    p_upper_arm += vxIv(v_upper_arm, IA_upper_arm);

    // + Link forearm
    //  - The spatial velocity:
    v_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * v_upper_arm;
    v_forearm(AZ) += qd(elbow);

    //  - The velocity-product acceleration term:
    motionCrossProductMx<Scalar>(v_forearm, vcross);
    c_forearm = vcross.col(AZ) * qd(elbow);

    //  - The bias force term:
    p_forearm += vxIv(v_forearm, IA_forearm);

    // + Link wrist_1
    //  - The spatial velocity:
    v_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * v_forearm;
    v_wrist_1(AZ) += qd(wr1);

    //  - The velocity-product acceleration term:
    motionCrossProductMx<Scalar>(v_wrist_1, vcross);
    c_wrist_1 = vcross.col(AZ) * qd(wr1);

    //  - The bias force term:
    p_wrist_1 += vxIv(v_wrist_1, IA_wrist_1);

    // + Link wrist_2
    //  - The spatial velocity:
    v_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * v_wrist_1;
    v_wrist_2(AZ) += qd(wr2);

    //  - The velocity-product acceleration term:
    motionCrossProductMx<Scalar>(v_wrist_2, vcross);
    c_wrist_2 = vcross.col(AZ) * qd(wr2);

    //  - The bias force term:
    p_wrist_2 += vxIv(v_wrist_2, IA_wrist_2);

    // + Link wrist_3
    //  - The spatial velocity:
    v_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * v_wrist_2;
    v_wrist_3(AZ) += qd(wr3);

    //  - The velocity-product acceleration term:
    motionCrossProductMx<Scalar>(v_wrist_3, vcross);
    c_wrist_3 = vcross.col(AZ) * qd(wr3);

    //  - The bias force term:
    p_wrist_3 += vxIv(v_wrist_3, IA_wrist_3);


// ---------------------- SECOND PASS ---------------------- //
    Force pa;

    // + Link wrist_3
    wrist_3_u = tau(wr3) - p_wrist_3(AZ);
    wrist_3_U = IA_wrist_3.col(AZ);
    wrist_3_D = wrist_3_U(AZ);

    compute_Ia_revolute(IA_wrist_3, wrist_3_U, wrist_3_D, Ia_r);  // same as: Ia_r = IA_wrist_3 - wrist_3_U/wrist_3_D * wrist_3_U.transpose();
    pa = p_wrist_3 + Ia_r * c_wrist_3 + wrist_3_U * wrist_3_u/wrist_3_D;
    ctransform_Ia_revolute(Ia_r, xt.m_wrist_3_X_wrist_2.ct, IaB);
    IA_wrist_2 += IaB;
    p_wrist_2 += xt.m_wrist_3_X_wrist_2.wrist_2_XF_wrist_3() * pa;

    // + Link wrist_2
    wrist_2_u = tau(wr2) - p_wrist_2(AZ);
    wrist_2_U = IA_wrist_2.col(AZ);
    wrist_2_D = wrist_2_U(AZ);

    compute_Ia_revolute(IA_wrist_2, wrist_2_U, wrist_2_D, Ia_r);  // same as: Ia_r = IA_wrist_2 - wrist_2_U/wrist_2_D * wrist_2_U.transpose();
    pa = p_wrist_2 + Ia_r * c_wrist_2 + wrist_2_U * wrist_2_u/wrist_2_D;
    ctransform_Ia_revolute(Ia_r, xt.m_wrist_2_X_wrist_1.ct, IaB);
    IA_wrist_1 += IaB;
    p_wrist_1 += xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * pa;

    // + Link wrist_1
    wrist_1_u = tau(wr1) - p_wrist_1(AZ);
    wrist_1_U = IA_wrist_1.col(AZ);
    wrist_1_D = wrist_1_U(AZ);

    compute_Ia_revolute(IA_wrist_1, wrist_1_U, wrist_1_D, Ia_r);  // same as: Ia_r = IA_wrist_1 - wrist_1_U/wrist_1_D * wrist_1_U.transpose();
    pa = p_wrist_1 + Ia_r * c_wrist_1 + wrist_1_U * wrist_1_u/wrist_1_D;
    ctransform_Ia_revolute(Ia_r, xt.m_wrist_1_X_forearm.ct, IaB);
    IA_forearm += IaB;
    p_forearm += xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * pa;

    // + Link forearm
    forearm_u = tau(elbow) - p_forearm(AZ);
    forearm_U = IA_forearm.col(AZ);
    forearm_D = forearm_U(AZ);

    compute_Ia_revolute(IA_forearm, forearm_U, forearm_D, Ia_r);  // same as: Ia_r = IA_forearm - forearm_U/forearm_D * forearm_U.transpose();
    pa = p_forearm + Ia_r * c_forearm + forearm_U * forearm_u/forearm_D;
    ctransform_Ia_revolute(Ia_r, xt.m_forearm_X_upper_arm.ct, IaB);
    IA_upper_arm += IaB;
    p_upper_arm += xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * pa;

    // + Link upper_arm
    upper_arm_u = tau(shoulder_lift) - p_upper_arm(AZ);
    upper_arm_U = IA_upper_arm.col(AZ);
    upper_arm_D = upper_arm_U(AZ);

    compute_Ia_revolute(IA_upper_arm, upper_arm_U, upper_arm_D, Ia_r);  // same as: Ia_r = IA_upper_arm - upper_arm_U/upper_arm_D * upper_arm_U.transpose();
    pa = p_upper_arm + Ia_r * c_upper_arm + upper_arm_U * upper_arm_u/upper_arm_D;
    ctransform_Ia_revolute(Ia_r, xt.m_upper_arm_X_shoulder.ct, IaB);
    IA_shoulder += IaB;
    p_shoulder += xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * pa;

    // + Link shoulder
    shoulder_u = tau(shoulder_pan) - p_shoulder(AZ);
    shoulder_U = IA_shoulder.col(AZ);
    shoulder_D = shoulder_U(AZ);



// ---------------------- THIRD PASS ---------------------- //
    a_shoulder = xt.m_shoulder_X_base.shoulder_XM_base().matrix().col(LZ) * iit::rbd::g;
    qdd(shoulder_pan) = (shoulder_u - shoulder_U.dot(a_shoulder)) / shoulder_D;
    a_shoulder(AZ) += qdd(shoulder_pan);

    a_upper_arm = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder() * a_shoulder + c_upper_arm;
    qdd(shoulder_lift) = (upper_arm_u - upper_arm_U.dot(a_upper_arm)) / upper_arm_D;
    a_upper_arm(AZ) += qdd(shoulder_lift);

    a_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a_upper_arm + c_forearm;
    qdd(elbow) = (forearm_u - forearm_U.dot(a_forearm)) / forearm_D;
    a_forearm(AZ) += qdd(elbow);

    a_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a_forearm + c_wrist_1;
    qdd(wr1) = (wrist_1_u - wrist_1_U.dot(a_wrist_1)) / wrist_1_D;
    a_wrist_1(AZ) += qdd(wr1);

    a_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * a_wrist_1 + c_wrist_2;
    qdd(wr2) = (wrist_2_u - wrist_2_U.dot(a_wrist_2)) / wrist_2_D;
    a_wrist_2(AZ) += qdd(wr2);

    a_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * a_wrist_2 + c_wrist_3;
    qdd(wr3) = (wrist_3_u - wrist_3_U.dot(a_wrist_3)) / wrist_3_D;
    a_wrist_3(AZ) += qdd(wr3);


}

