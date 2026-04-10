#include <iit/rbd/robcogen_commons.h>

#include "inverse_dynamics.h"


// Initialization of static-const data

const typename ur5::rcg2::InverseDynamics::ExtForces
ur5::rcg2::InverseDynamics::zeroExtForces(Force::Zero());


ur5::rcg2::InverseDynamics::InverseDynamics(const InertiaProperties& inertia, Transforms& transforms) :
    // the local aliases for the inertia tensors:
    I_shoulder( inertia.getTensor_shoulder() ),
    I_upper_arm( inertia.getTensor_upper_arm() ),
    I_forearm( inertia.getTensor_forearm() ),
    I_wrist_1( inertia.getTensor_wrist_1() ),
    I_wrist_2( inertia.getTensor_wrist_2() ),
    I_wrist_3( inertia.getTensor_wrist_3() ),
    xt(transforms)
{
    v_shoulder.setZero();
    v_upper_arm.setZero();
    v_forearm.setZero();
    v_wrist_1.setZero();
    v_wrist_2.setZero();
    v_wrist_3.setZero();

    vcross.setZero();
}


void ur5::rcg2::InverseDynamics::InverseDynamics::G_terms(JState_t& tau)
{
    using namespace iit::rbd;
    // Link 'shoulder'
    a_shoulder = (xt.m_shoulder_X_base.shoulder_XM_base()).matrix().col(iit::rbd::LZ) * iit::rbd::g;
    f_shoulder = I_shoulder * a_shoulder;

    // Link 'upper_arm'
    a_upper_arm = (xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder()) * a_shoulder;
    f_upper_arm = I_upper_arm * a_upper_arm;

    // Link 'forearm'
    a_forearm = (xt.m_forearm_X_upper_arm.forearm_XM_upper_arm()) * a_upper_arm;
    f_forearm = I_forearm * a_forearm;

    // Link 'wrist_1'
    a_wrist_1 = (xt.m_wrist_1_X_forearm.wrist_1_XM_forearm()) * a_forearm;
    f_wrist_1 = I_wrist_1 * a_wrist_1;

    // Link 'wrist_2'
    a_wrist_2 = (xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1()) * a_wrist_1;
    f_wrist_2 = I_wrist_2 * a_wrist_2;

    // Link 'wrist_3'
    a_wrist_3 = (xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2()) * a_wrist_2;
    f_wrist_3 = I_wrist_3 * a_wrist_3;


    secondPass(tau);
}

void ur5::rcg2::InverseDynamics::InverseDynamics::C_terms(JState_t& tau, const JState_t& qd)
{
    using namespace iit::rbd;
    // Link 'shoulder'
    v_shoulder(AZ) = qd(shoulder_pan);   // v_shoulder = vJ, for the first link of a fixed base robot
    f_shoulder = vxIv(qd(shoulder_pan), I_shoulder);

    // Link 'upper_arm'
    v_upper_arm = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder() * v_shoulder;
    v_upper_arm(AZ) += qd(shoulder_lift);
    motionCrossProductMx<Scalar>(v_upper_arm, vcross);

    a_upper_arm = vcross.col(AZ) * qd(shoulder_lift);
    f_upper_arm = I_upper_arm * a_upper_arm + vxIv(v_upper_arm, I_upper_arm);

    // Link 'forearm'
    v_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * v_upper_arm;
    v_forearm(AZ) += qd(elbow);
    motionCrossProductMx<Scalar>(v_forearm, vcross);

    a_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a_upper_arm + vcross.col(AZ) * qd(elbow);
    f_forearm = I_forearm * a_forearm + vxIv(v_forearm, I_forearm);

    // Link 'wrist_1'
    v_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * v_forearm;
    v_wrist_1(AZ) += qd(wr1);
    motionCrossProductMx<Scalar>(v_wrist_1, vcross);

    a_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a_forearm + vcross.col(AZ) * qd(wr1);
    f_wrist_1 = I_wrist_1 * a_wrist_1 + vxIv(v_wrist_1, I_wrist_1);

    // Link 'wrist_2'
    v_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * v_wrist_1;
    v_wrist_2(AZ) += qd(wr2);
    motionCrossProductMx<Scalar>(v_wrist_2, vcross);

    a_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * a_wrist_1 + vcross.col(AZ) * qd(wr2);
    f_wrist_2 = I_wrist_2 * a_wrist_2 + vxIv(v_wrist_2, I_wrist_2);

    // Link 'wrist_3'
    v_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * v_wrist_2;
    v_wrist_3(AZ) += qd(wr3);
    motionCrossProductMx<Scalar>(v_wrist_3, vcross);

    a_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * a_wrist_2 + vcross.col(AZ) * qd(wr3);
    f_wrist_3 = I_wrist_3 * a_wrist_3 + vxIv(v_wrist_3, I_wrist_3);


    secondPass(tau);
}


void ur5::rcg2::InverseDynamics::InverseDynamics::firstPass(const JState_t& qd, const JState_t& qdd, const ExtForces& fext)
{
    using namespace iit::rbd;
    // Link 'shoulder'
    v_shoulder(AZ) = qd(shoulder_pan);   // v_shoulder = vJ, for the first link of a fixed base robot
    a_shoulder = xt.m_shoulder_X_base.shoulder_XM_base().matrix().col(LZ) * iit::rbd::g;
    a_shoulder(AZ) += qdd(shoulder_pan);
    f_shoulder = I_shoulder * a_shoulder + vxIv(qd(shoulder_pan), I_shoulder) - fext[shoulder];

    // Link 'upper_arm'
    v_upper_arm = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder() * v_shoulder;
    v_upper_arm(AZ) += qd(shoulder_lift);

    motionCrossProductMx<Scalar>(v_upper_arm, vcross);

    a_upper_arm = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder() * a_shoulder + vcross.col(AZ) * qd(shoulder_lift);
    a_upper_arm(AZ) += qdd(shoulder_lift);

    f_upper_arm = I_upper_arm * a_upper_arm + vxIv(v_upper_arm, I_upper_arm) - fext[upper_arm];

    // Link 'forearm'
    v_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * v_upper_arm;
    v_forearm(AZ) += qd(elbow);

    motionCrossProductMx<Scalar>(v_forearm, vcross);

    a_forearm = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a_upper_arm + vcross.col(AZ) * qd(elbow);
    a_forearm(AZ) += qdd(elbow);

    f_forearm = I_forearm * a_forearm + vxIv(v_forearm, I_forearm) - fext[forearm];

    // Link 'wrist_1'
    v_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * v_forearm;
    v_wrist_1(AZ) += qd(wr1);

    motionCrossProductMx<Scalar>(v_wrist_1, vcross);

    a_wrist_1 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a_forearm + vcross.col(AZ) * qd(wr1);
    a_wrist_1(AZ) += qdd(wr1);

    f_wrist_1 = I_wrist_1 * a_wrist_1 + vxIv(v_wrist_1, I_wrist_1) - fext[wrist_1];

    // Link 'wrist_2'
    v_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * v_wrist_1;
    v_wrist_2(AZ) += qd(wr2);

    motionCrossProductMx<Scalar>(v_wrist_2, vcross);

    a_wrist_2 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * a_wrist_1 + vcross.col(AZ) * qd(wr2);
    a_wrist_2(AZ) += qdd(wr2);

    f_wrist_2 = I_wrist_2 * a_wrist_2 + vxIv(v_wrist_2, I_wrist_2) - fext[wrist_2];

    // Link 'wrist_3'
    v_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * v_wrist_2;
    v_wrist_3(AZ) += qd(wr3);

    motionCrossProductMx<Scalar>(v_wrist_3, vcross);

    a_wrist_3 = xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * a_wrist_2 + vcross.col(AZ) * qd(wr3);
    a_wrist_3(AZ) += qdd(wr3);

    f_wrist_3 = I_wrist_3 * a_wrist_3 + vxIv(v_wrist_3, I_wrist_3) - fext[wrist_3];


}


void ur5::rcg2::InverseDynamics::InverseDynamics::secondPass(JState_t& tau)
{
    using namespace iit::rbd;
    // Link 'wrist_3'
    tau(wr3) = f_wrist_3(AZ);
    f_wrist_2 += xt.m_wrist_3_X_wrist_2.wrist_2_XF_wrist_3() * f_wrist_3;

    // Link 'wrist_2'
    tau(wr2) = f_wrist_2(AZ);
    f_wrist_1 += xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * f_wrist_2;

    // Link 'wrist_1'
    tau(wr1) = f_wrist_1(AZ);
    f_forearm += xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * f_wrist_1;

    // Link 'forearm'
    tau(elbow) = f_forearm(AZ);
    f_upper_arm += xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * f_forearm;

    // Link 'upper_arm'
    tau(shoulder_lift) = f_upper_arm(AZ);
    f_shoulder += xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * f_upper_arm;

    // Link 'shoulder'
    tau(shoulder_pan) = f_shoulder(AZ);

}

