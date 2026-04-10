#include "aba_hinv.h"


ur5::rcg2::ABA_Hinv::ABA_Hinv(const InertiaProperties& ip, Transforms& tf)
  : ip(ip), xt(tf),
    IA_wrist_3(ip.getTensor_wrist_3()),
    D_shoulder(IA_shoulder(iit::rbd::AZ,iit::rbd::AZ)),
    D_upper_arm(IA_upper_arm(iit::rbd::AZ,iit::rbd::AZ)),
    D_forearm(IA_forearm(iit::rbd::AZ,iit::rbd::AZ)),
    D_wrist_1(IA_wrist_1(iit::rbd::AZ,iit::rbd::AZ)),
    D_wrist_2(IA_wrist_2(iit::rbd::AZ,iit::rbd::AZ)),
    D_wrist_3(IA_wrist_3(iit::rbd::AZ,iit::rbd::AZ))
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
    IaB.setZero();
}


void ur5::rcg2::ABA_Hinv::ABA_Hinv::jsim_inverse(const JointState& q, Hinv_t& Hi)
{
    using namespace iit::rbd;
    IA_shoulder = ip.getTensor_shoulder();
    IA_upper_arm = ip.getTensor_upper_arm();
    IA_forearm = ip.getTensor_forearm();
    IA_wrist_1 = ip.getTensor_wrist_1();
    IA_wrist_2 = ip.getTensor_wrist_2();

    // Inward sweep for articulated inertia //

    Column6 U;

    xt.m_wrist_3_X_wrist_2(q);
    U = IA_wrist_3.col(AZ);
    T_wrist_3 = U / D_wrist_3;
    propagate_IA_across_revolute_joint(IA_wrist_3, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_wrist_3_X_wrist_2.ct, IaB);
    IA_wrist_2 += IaB;


    xt.m_wrist_2_X_wrist_1(q);
    U = IA_wrist_2.col(AZ);
    T_wrist_2 = U / D_wrist_2;
    propagate_IA_across_revolute_joint(IA_wrist_2, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_wrist_2_X_wrist_1.ct, IaB);
    IA_wrist_1 += IaB;


    xt.m_wrist_1_X_forearm(q);
    U = IA_wrist_1.col(AZ);
    T_wrist_1 = U / D_wrist_1;
    propagate_IA_across_revolute_joint(IA_wrist_1, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_wrist_1_X_forearm.ct, IaB);
    IA_forearm += IaB;


    xt.m_forearm_X_upper_arm(q);
    U = IA_forearm.col(AZ);
    T_forearm = U / D_forearm;
    propagate_IA_across_revolute_joint(IA_forearm, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_forearm_X_upper_arm.ct, IaB);
    IA_upper_arm += IaB;


    xt.m_upper_arm_X_shoulder(q);
    U = IA_upper_arm.col(AZ);
    T_upper_arm = U / D_upper_arm;
    propagate_IA_across_revolute_joint(IA_upper_arm, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_upper_arm_X_shoulder.ct, IaB);
    IA_shoulder += IaB;





    // Inward sweep for the bias force //
    Force pIn;
    Scalar aux;
    //
    // Joint wr3 ...
    //
    pIn = xt.m_wrist_3_X_wrist_2.wrist_2_XF_wrist_3() * T_wrist_3;
    //    ... on joint wr2
    aux = - pIn(AZ) / D_wrist_2;
    Hi(wr2,wr3) = aux;
    pIn = xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * ( pIn + IA_wrist_2.col(AZ) * aux );
    //    ... on joint wr1
    aux = - pIn(AZ) / D_wrist_1;
    Hi(wr1,wr3) = aux;
    pIn = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * ( pIn + IA_wrist_1.col(AZ) * aux );
    //    ... on joint elbow
    aux = - pIn(AZ) / D_forearm;
    Hi(elbow,wr3) = aux;
    pIn = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * ( pIn + IA_forearm.col(AZ) * aux );
    //    ... on joint shoulder_lift
    aux = - pIn(AZ) / D_upper_arm;
    Hi(shoulder_lift,wr3) = aux;
    pIn = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * ( pIn + IA_upper_arm.col(AZ) * aux );
    //    ... on joint shoulder_pan
    aux = - pIn(AZ) / D_shoulder;
    Hi(shoulder_pan,wr3) = Hi(wr3,shoulder_pan) = aux;
    //    ... on shoulder; a_{shoulder ↶ wr3} is sparse, we store just a scalar
    Scalar a__shoulder_chain__by_wr3 = -aux;

    //
    // Joint wr2 ...
    //
    pIn = xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * T_wrist_2;
    //    ... on joint wr1
    aux = - pIn(AZ) / D_wrist_1;
    Hi(wr1,wr2) = aux;
    pIn = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * ( pIn + IA_wrist_1.col(AZ) * aux );
    //    ... on joint elbow
    aux = - pIn(AZ) / D_forearm;
    Hi(elbow,wr2) = aux;
    pIn = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * ( pIn + IA_forearm.col(AZ) * aux );
    //    ... on joint shoulder_lift
    aux = - pIn(AZ) / D_upper_arm;
    Hi(shoulder_lift,wr2) = aux;
    pIn = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * ( pIn + IA_upper_arm.col(AZ) * aux );
    //    ... on joint shoulder_pan
    aux = - pIn(AZ) / D_shoulder;
    Hi(shoulder_pan,wr2) = Hi(wr2,shoulder_pan) = aux;
    //    ... on shoulder; a_{shoulder ↶ wr2} is sparse, we store just a scalar
    Scalar a__shoulder_chain__by_wr2 = -aux;

    //
    // Joint wr1 ...
    //
    pIn = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * T_wrist_1;
    //    ... on joint elbow
    aux = - pIn(AZ) / D_forearm;
    Hi(elbow,wr1) = aux;
    pIn = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * ( pIn + IA_forearm.col(AZ) * aux );
    //    ... on joint shoulder_lift
    aux = - pIn(AZ) / D_upper_arm;
    Hi(shoulder_lift,wr1) = aux;
    pIn = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * ( pIn + IA_upper_arm.col(AZ) * aux );
    //    ... on joint shoulder_pan
    aux = - pIn(AZ) / D_shoulder;
    Hi(shoulder_pan,wr1) = Hi(wr1,shoulder_pan) = aux;
    //    ... on shoulder; a_{shoulder ↶ wr1} is sparse, we store just a scalar
    Scalar a__shoulder_chain__by_wr1 = -aux;

    //
    // Joint elbow ...
    //
    pIn = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * T_forearm;
    //    ... on joint shoulder_lift
    aux = - pIn(AZ) / D_upper_arm;
    Hi(shoulder_lift,elbow) = aux;
    pIn = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * ( pIn + IA_upper_arm.col(AZ) * aux );
    //    ... on joint shoulder_pan
    aux = - pIn(AZ) / D_shoulder;
    Hi(shoulder_pan,elbow) = Hi(elbow,shoulder_pan) = aux;
    //    ... on shoulder; a_{shoulder ↶ elbow} is sparse, we store just a scalar
    Scalar a__shoulder_chain__by_elbow = -aux;

    //
    // Joint shoulder_lift ...
    //
    pIn = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * T_upper_arm;
    //    ... on joint shoulder_pan
    aux = - pIn(AZ) / D_shoulder;
    Hi(shoulder_pan,shoulder_lift) = Hi(shoulder_lift,shoulder_pan) = aux;
    //    ... on shoulder; a_{shoulder ↶ shoulder_lift} is sparse, we store just a scalar
    Scalar a__shoulder_chain__by_shoulder_lift = -aux;



    Hi(shoulder_pan,shoulder_pan) = 1/D_shoulder; // special case, first moving body

    // ------------------- //
    // Outward sweep start //
    // ------------------- //

    //
    // Joint shoulder_lift ...
    //
    Acceleration upper_arm_C_shoulder = xt.m_upper_arm_X_shoulder.upper_arm_XM_shoulder().matrix().col(AZ);
    Hi(shoulder_lift,shoulder_lift) = 1/D_upper_arm + T_upper_arm.transpose() * (upper_arm_C_shoulder * a__shoulder_chain__by_shoulder_lift);
    //    ... affected by elbow
    Acceleration a__upper_arm_chain__by_elbow = upper_arm_C_shoulder * a__shoulder_chain__by_elbow;

    Hi(shoulder_lift,elbow) = Hi(shoulder_lift,elbow) + T_upper_arm.transpose() * a__upper_arm_chain__by_elbow;
    Hi(elbow,shoulder_lift) = Hi(shoulder_lift,elbow);

    a__upper_arm_chain__by_elbow(AZ) -= Hi(shoulder_lift,elbow);  // a_{upper_arm ↶ elbow}
    //    ... affected by wr1
    Acceleration a__upper_arm_chain__by_wr1 = upper_arm_C_shoulder * a__shoulder_chain__by_wr1;

    Hi(shoulder_lift,wr1) = Hi(shoulder_lift,wr1) + T_upper_arm.transpose() * a__upper_arm_chain__by_wr1;
    Hi(wr1,shoulder_lift) = Hi(shoulder_lift,wr1);

    a__upper_arm_chain__by_wr1(AZ) -= Hi(shoulder_lift,wr1);  // a_{upper_arm ↶ wr1}
    //    ... affected by wr2
    Acceleration a__upper_arm_chain__by_wr2 = upper_arm_C_shoulder * a__shoulder_chain__by_wr2;

    Hi(shoulder_lift,wr2) = Hi(shoulder_lift,wr2) + T_upper_arm.transpose() * a__upper_arm_chain__by_wr2;
    Hi(wr2,shoulder_lift) = Hi(shoulder_lift,wr2);

    a__upper_arm_chain__by_wr2(AZ) -= Hi(shoulder_lift,wr2);  // a_{upper_arm ↶ wr2}
    //    ... affected by wr3
    Acceleration a__upper_arm_chain__by_wr3 = upper_arm_C_shoulder * a__shoulder_chain__by_wr3;

    Hi(shoulder_lift,wr3) = Hi(shoulder_lift,wr3) + T_upper_arm.transpose() * a__upper_arm_chain__by_wr3;
    Hi(wr3,shoulder_lift) = Hi(shoulder_lift,wr3);

    a__upper_arm_chain__by_wr3(AZ) -= Hi(shoulder_lift,wr3);  // a_{upper_arm ↶ wr3}
    //
    // Joint elbow ...
    //
    Hi(elbow,elbow) = 1/D_forearm + T_forearm.transpose() * (xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a__upper_arm_chain__by_elbow);
    //    ... affected by wr1
    a__upper_arm_chain__by_wr1 = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a__upper_arm_chain__by_wr1;

    Hi(elbow,wr1) = Hi(elbow,wr1) + T_forearm.transpose() * a__upper_arm_chain__by_wr1;
    Hi(wr1,elbow) = Hi(elbow,wr1);

    a__upper_arm_chain__by_wr1(AZ) -= Hi(elbow,wr1);  // a_{forearm ↶ wr1}
    //    ... affected by wr2
    a__upper_arm_chain__by_wr2 = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a__upper_arm_chain__by_wr2;

    Hi(elbow,wr2) = Hi(elbow,wr2) + T_forearm.transpose() * a__upper_arm_chain__by_wr2;
    Hi(wr2,elbow) = Hi(elbow,wr2);

    a__upper_arm_chain__by_wr2(AZ) -= Hi(elbow,wr2);  // a_{forearm ↶ wr2}
    //    ... affected by wr3
    a__upper_arm_chain__by_wr3 = xt.m_forearm_X_upper_arm.forearm_XM_upper_arm() * a__upper_arm_chain__by_wr3;

    Hi(elbow,wr3) = Hi(elbow,wr3) + T_forearm.transpose() * a__upper_arm_chain__by_wr3;
    Hi(wr3,elbow) = Hi(elbow,wr3);

    a__upper_arm_chain__by_wr3(AZ) -= Hi(elbow,wr3);  // a_{forearm ↶ wr3}
    //
    // Joint wr1 ...
    //
    Hi(wr1,wr1) = 1/D_wrist_1 + T_wrist_1.transpose() * (xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a__upper_arm_chain__by_wr1);
    //    ... affected by wr2
    a__upper_arm_chain__by_wr2 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a__upper_arm_chain__by_wr2;

    Hi(wr1,wr2) = Hi(wr1,wr2) + T_wrist_1.transpose() * a__upper_arm_chain__by_wr2;
    Hi(wr2,wr1) = Hi(wr1,wr2);

    a__upper_arm_chain__by_wr2(AZ) -= Hi(wr1,wr2);  // a_{wrist_1 ↶ wr2}
    //    ... affected by wr3
    a__upper_arm_chain__by_wr3 = xt.m_wrist_1_X_forearm.wrist_1_XM_forearm() * a__upper_arm_chain__by_wr3;

    Hi(wr1,wr3) = Hi(wr1,wr3) + T_wrist_1.transpose() * a__upper_arm_chain__by_wr3;
    Hi(wr3,wr1) = Hi(wr1,wr3);

    a__upper_arm_chain__by_wr3(AZ) -= Hi(wr1,wr3);  // a_{wrist_1 ↶ wr3}
    //
    // Joint wr2 ...
    //
    Hi(wr2,wr2) = 1/D_wrist_2 + T_wrist_2.transpose() * (xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * a__upper_arm_chain__by_wr2);
    //    ... affected by wr3
    a__upper_arm_chain__by_wr3 = xt.m_wrist_2_X_wrist_1.wrist_2_XM_wrist_1() * a__upper_arm_chain__by_wr3;

    Hi(wr2,wr3) = Hi(wr2,wr3) + T_wrist_2.transpose() * a__upper_arm_chain__by_wr3;
    Hi(wr3,wr2) = Hi(wr2,wr3);

    a__upper_arm_chain__by_wr3(AZ) -= Hi(wr2,wr3);  // a_{wrist_2 ↶ wr3}
    //
    // Joint wr3 ...
    //
    Hi(wr3,wr3) = 1/D_wrist_3 + T_wrist_3.transpose() * (xt.m_wrist_3_X_wrist_2.wrist_3_XM_wrist_2() * a__upper_arm_chain__by_wr3);
}

