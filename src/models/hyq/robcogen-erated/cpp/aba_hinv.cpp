#include "aba_hinv.h"


hyq::rcg2::ABA_Hinv::ABA_Hinv(const InertiaProperties& ip, Transforms& tf)
  : ip(ip), xt(tf),
    IA_LF_lowerleg(ip.getTensor_LF_lowerleg()),
    IA_RF_lowerleg(ip.getTensor_RF_lowerleg()),
    IA_LH_lowerleg(ip.getTensor_LH_lowerleg()),
    IA_RH_lowerleg(ip.getTensor_RH_lowerleg()),
    D_LF_hipassembly(IA_LF_hipassembly(iit::rbd::AZ,iit::rbd::AZ)),
    D_LF_upperleg(IA_LF_upperleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_LF_lowerleg(IA_LF_lowerleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_RF_hipassembly(IA_RF_hipassembly(iit::rbd::AZ,iit::rbd::AZ)),
    D_RF_upperleg(IA_RF_upperleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_RF_lowerleg(IA_RF_lowerleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_LH_hipassembly(IA_LH_hipassembly(iit::rbd::AZ,iit::rbd::AZ)),
    D_LH_upperleg(IA_LH_upperleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_LH_lowerleg(IA_LH_lowerleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_RH_hipassembly(IA_RH_hipassembly(iit::rbd::AZ,iit::rbd::AZ)),
    D_RH_upperleg(IA_RH_upperleg(iit::rbd::AZ,iit::rbd::AZ)),
    D_RH_lowerleg(IA_RH_lowerleg(iit::rbd::AZ,iit::rbd::AZ))
{
    v_LF_hipassembly.setZero();
    c_LF_hipassembly.setZero();
    v_LF_upperleg.setZero();
    c_LF_upperleg.setZero();
    v_LF_lowerleg.setZero();
    c_LF_lowerleg.setZero();
    v_RF_hipassembly.setZero();
    c_RF_hipassembly.setZero();
    v_RF_upperleg.setZero();
    c_RF_upperleg.setZero();
    v_RF_lowerleg.setZero();
    c_RF_lowerleg.setZero();
    v_LH_hipassembly.setZero();
    c_LH_hipassembly.setZero();
    v_LH_upperleg.setZero();
    c_LH_upperleg.setZero();
    v_LH_lowerleg.setZero();
    c_LH_lowerleg.setZero();
    v_RH_hipassembly.setZero();
    c_RH_hipassembly.setZero();
    v_RH_upperleg.setZero();
    c_RH_upperleg.setZero();
    v_RH_lowerleg.setZero();
    c_RH_lowerleg.setZero();
    IaB.setZero();
}


void hyq::rcg2::ABA_Hinv::ABA_Hinv::jsim_inverse(const JointState& q, Matrix66& phi0, Finv_t& Finv, Hinv_t& Hi)
{
    using namespace iit::rbd;
    IA_trunk = ip.getTensor_trunk();
    IA_LF_hipassembly = ip.getTensor_LF_hipassembly();
    IA_LF_upperleg = ip.getTensor_LF_upperleg();
    IA_RF_hipassembly = ip.getTensor_RF_hipassembly();
    IA_RF_upperleg = ip.getTensor_RF_upperleg();
    IA_LH_hipassembly = ip.getTensor_LH_hipassembly();
    IA_LH_upperleg = ip.getTensor_LH_upperleg();
    IA_RH_hipassembly = ip.getTensor_RH_hipassembly();
    IA_RH_upperleg = ip.getTensor_RH_upperleg();

    // Inward sweep for articulated inertia //

    Column6 U;

    xt.m_RH_lowerleg_X_RH_upperleg(q);
    U = IA_RH_lowerleg.col(AZ);
    T_RH_lowerleg = U / D_RH_lowerleg;
    propagate_IA_across_revolute_joint(IA_RH_lowerleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RH_lowerleg_X_RH_upperleg.ct, IaB);
    IA_RH_upperleg += IaB;


    xt.m_RH_upperleg_X_RH_hipassembly(q);
    U = IA_RH_upperleg.col(AZ);
    T_RH_upperleg = U / D_RH_upperleg;
    propagate_IA_across_revolute_joint(IA_RH_upperleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RH_upperleg_X_RH_hipassembly.ct, IaB);
    IA_RH_hipassembly += IaB;


    xt.m_RH_hipassembly_X_trunk(q);
    U = IA_RH_hipassembly.col(AZ);
    T_RH_hipassembly = U / D_RH_hipassembly;
    propagate_IA_across_revolute_joint(IA_RH_hipassembly, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RH_hipassembly_X_trunk.ct, IaB);
    IA_trunk += IaB;


    xt.m_LH_lowerleg_X_LH_upperleg(q);
    U = IA_LH_lowerleg.col(AZ);
    T_LH_lowerleg = U / D_LH_lowerleg;
    propagate_IA_across_revolute_joint(IA_LH_lowerleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LH_lowerleg_X_LH_upperleg.ct, IaB);
    IA_LH_upperleg += IaB;


    xt.m_LH_upperleg_X_LH_hipassembly(q);
    U = IA_LH_upperleg.col(AZ);
    T_LH_upperleg = U / D_LH_upperleg;
    propagate_IA_across_revolute_joint(IA_LH_upperleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LH_upperleg_X_LH_hipassembly.ct, IaB);
    IA_LH_hipassembly += IaB;


    xt.m_LH_hipassembly_X_trunk(q);
    U = IA_LH_hipassembly.col(AZ);
    T_LH_hipassembly = U / D_LH_hipassembly;
    propagate_IA_across_revolute_joint(IA_LH_hipassembly, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LH_hipassembly_X_trunk.ct, IaB);
    IA_trunk += IaB;


    xt.m_RF_lowerleg_X_RF_upperleg(q);
    U = IA_RF_lowerleg.col(AZ);
    T_RF_lowerleg = U / D_RF_lowerleg;
    propagate_IA_across_revolute_joint(IA_RF_lowerleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RF_lowerleg_X_RF_upperleg.ct, IaB);
    IA_RF_upperleg += IaB;


    xt.m_RF_upperleg_X_RF_hipassembly(q);
    U = IA_RF_upperleg.col(AZ);
    T_RF_upperleg = U / D_RF_upperleg;
    propagate_IA_across_revolute_joint(IA_RF_upperleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RF_upperleg_X_RF_hipassembly.ct, IaB);
    IA_RF_hipassembly += IaB;


    xt.m_RF_hipassembly_X_trunk(q);
    U = IA_RF_hipassembly.col(AZ);
    T_RF_hipassembly = U / D_RF_hipassembly;
    propagate_IA_across_revolute_joint(IA_RF_hipassembly, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_RF_hipassembly_X_trunk.ct, IaB);
    IA_trunk += IaB;


    xt.m_LF_lowerleg_X_LF_upperleg(q);
    U = IA_LF_lowerleg.col(AZ);
    T_LF_lowerleg = U / D_LF_lowerleg;
    propagate_IA_across_revolute_joint(IA_LF_lowerleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LF_lowerleg_X_LF_upperleg.ct, IaB);
    IA_LF_upperleg += IaB;


    xt.m_LF_upperleg_X_LF_hipassembly(q);
    U = IA_LF_upperleg.col(AZ);
    T_LF_upperleg = U / D_LF_upperleg;
    propagate_IA_across_revolute_joint(IA_LF_upperleg, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LF_upperleg_X_LF_hipassembly.ct, IaB);
    IA_LF_hipassembly += IaB;


    xt.m_LF_hipassembly_X_trunk(q);
    U = IA_LF_hipassembly.col(AZ);
    T_LF_hipassembly = U / D_LF_hipassembly;
    propagate_IA_across_revolute_joint(IA_LF_hipassembly, aux_Ia_r);
    ctransform_Ia_revolute(aux_Ia_r, xt.m_LF_hipassembly_X_trunk.ct, IaB);
    IA_trunk += IaB;


    phi0 = IA_trunk.inverse();//TODO use specialized routine

    // Inward sweep for the bias force //
    Force pIn;
    Scalar aux;
    //
    // Joint RH_KFE ...
    //
    pIn = xt.m_RH_lowerleg_X_RH_upperleg.RH_upperleg_XF_RH_lowerleg() * T_RH_lowerleg;
    //    ... on joint RH_HFE
    aux = - pIn(AZ) / D_RH_upperleg;
    Hi(RH_HFE,RH_KFE) = aux;
    pIn = xt.m_RH_upperleg_X_RH_hipassembly.RH_hipassembly_XF_RH_upperleg() * ( pIn + IA_RH_upperleg.col(AZ) * aux );
    //    ... on joint RH_HAA
    aux = - pIn(AZ) / D_RH_hipassembly;
    Hi(RH_HAA,RH_KFE) = aux;
    pIn = xt.m_RH_hipassembly_X_trunk.trunk_XF_RH_hipassembly() * ( pIn + IA_RH_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RH_KFE = phi0 * pIn;  // a_{trunk ↶ RH_KFE}
    Finv.col(RH_KFE) = - a__trunk_chain__by_RH_KFE;

    //
    // Joint RH_HFE ...
    //
    pIn = xt.m_RH_upperleg_X_RH_hipassembly.RH_hipassembly_XF_RH_upperleg() * T_RH_upperleg;
    //    ... on joint RH_HAA
    aux = - pIn(AZ) / D_RH_hipassembly;
    Hi(RH_HAA,RH_HFE) = aux;
    pIn = xt.m_RH_hipassembly_X_trunk.trunk_XF_RH_hipassembly() * ( pIn + IA_RH_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RH_HFE = phi0 * pIn;  // a_{trunk ↶ RH_HFE}
    Finv.col(RH_HFE) = - a__trunk_chain__by_RH_HFE;

    //
    // Joint RH_HAA ...
    //
    pIn = xt.m_RH_hipassembly_X_trunk.trunk_XF_RH_hipassembly() * T_RH_hipassembly;
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RH_HAA = phi0 * pIn;  // a_{trunk ↶ RH_HAA}
    Finv.col(RH_HAA) = - a__trunk_chain__by_RH_HAA;

    //
    // Joint LH_KFE ...
    //
    pIn = xt.m_LH_lowerleg_X_LH_upperleg.LH_upperleg_XF_LH_lowerleg() * T_LH_lowerleg;
    //    ... on joint LH_HFE
    aux = - pIn(AZ) / D_LH_upperleg;
    Hi(LH_HFE,LH_KFE) = aux;
    pIn = xt.m_LH_upperleg_X_LH_hipassembly.LH_hipassembly_XF_LH_upperleg() * ( pIn + IA_LH_upperleg.col(AZ) * aux );
    //    ... on joint LH_HAA
    aux = - pIn(AZ) / D_LH_hipassembly;
    Hi(LH_HAA,LH_KFE) = aux;
    pIn = xt.m_LH_hipassembly_X_trunk.trunk_XF_LH_hipassembly() * ( pIn + IA_LH_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LH_KFE = phi0 * pIn;  // a_{trunk ↶ LH_KFE}
    Finv.col(LH_KFE) = - a__trunk_chain__by_LH_KFE;

    //
    // Joint LH_HFE ...
    //
    pIn = xt.m_LH_upperleg_X_LH_hipassembly.LH_hipassembly_XF_LH_upperleg() * T_LH_upperleg;
    //    ... on joint LH_HAA
    aux = - pIn(AZ) / D_LH_hipassembly;
    Hi(LH_HAA,LH_HFE) = aux;
    pIn = xt.m_LH_hipassembly_X_trunk.trunk_XF_LH_hipassembly() * ( pIn + IA_LH_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LH_HFE = phi0 * pIn;  // a_{trunk ↶ LH_HFE}
    Finv.col(LH_HFE) = - a__trunk_chain__by_LH_HFE;

    //
    // Joint LH_HAA ...
    //
    pIn = xt.m_LH_hipassembly_X_trunk.trunk_XF_LH_hipassembly() * T_LH_hipassembly;
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LH_HAA = phi0 * pIn;  // a_{trunk ↶ LH_HAA}
    Finv.col(LH_HAA) = - a__trunk_chain__by_LH_HAA;

    //
    // Joint RF_KFE ...
    //
    pIn = xt.m_RF_lowerleg_X_RF_upperleg.RF_upperleg_XF_RF_lowerleg() * T_RF_lowerleg;
    //    ... on joint RF_HFE
    aux = - pIn(AZ) / D_RF_upperleg;
    Hi(RF_HFE,RF_KFE) = aux;
    pIn = xt.m_RF_upperleg_X_RF_hipassembly.RF_hipassembly_XF_RF_upperleg() * ( pIn + IA_RF_upperleg.col(AZ) * aux );
    //    ... on joint RF_HAA
    aux = - pIn(AZ) / D_RF_hipassembly;
    Hi(RF_HAA,RF_KFE) = aux;
    pIn = xt.m_RF_hipassembly_X_trunk.trunk_XF_RF_hipassembly() * ( pIn + IA_RF_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RF_KFE = phi0 * pIn;  // a_{trunk ↶ RF_KFE}
    Finv.col(RF_KFE) = - a__trunk_chain__by_RF_KFE;

    //
    // Joint RF_HFE ...
    //
    pIn = xt.m_RF_upperleg_X_RF_hipassembly.RF_hipassembly_XF_RF_upperleg() * T_RF_upperleg;
    //    ... on joint RF_HAA
    aux = - pIn(AZ) / D_RF_hipassembly;
    Hi(RF_HAA,RF_HFE) = aux;
    pIn = xt.m_RF_hipassembly_X_trunk.trunk_XF_RF_hipassembly() * ( pIn + IA_RF_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RF_HFE = phi0 * pIn;  // a_{trunk ↶ RF_HFE}
    Finv.col(RF_HFE) = - a__trunk_chain__by_RF_HFE;

    //
    // Joint RF_HAA ...
    //
    pIn = xt.m_RF_hipassembly_X_trunk.trunk_XF_RF_hipassembly() * T_RF_hipassembly;
    //    ... on the robot base
    Acceleration a__trunk_chain__by_RF_HAA = phi0 * pIn;  // a_{trunk ↶ RF_HAA}
    Finv.col(RF_HAA) = - a__trunk_chain__by_RF_HAA;

    //
    // Joint LF_KFE ...
    //
    pIn = xt.m_LF_lowerleg_X_LF_upperleg.LF_upperleg_XF_LF_lowerleg() * T_LF_lowerleg;
    //    ... on joint LF_HFE
    aux = - pIn(AZ) / D_LF_upperleg;
    Hi(LF_HFE,LF_KFE) = aux;
    pIn = xt.m_LF_upperleg_X_LF_hipassembly.LF_hipassembly_XF_LF_upperleg() * ( pIn + IA_LF_upperleg.col(AZ) * aux );
    //    ... on joint LF_HAA
    aux = - pIn(AZ) / D_LF_hipassembly;
    Hi(LF_HAA,LF_KFE) = aux;
    pIn = xt.m_LF_hipassembly_X_trunk.trunk_XF_LF_hipassembly() * ( pIn + IA_LF_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LF_KFE = phi0 * pIn;  // a_{trunk ↶ LF_KFE}
    Finv.col(LF_KFE) = - a__trunk_chain__by_LF_KFE;

    //
    // Joint LF_HFE ...
    //
    pIn = xt.m_LF_upperleg_X_LF_hipassembly.LF_hipassembly_XF_LF_upperleg() * T_LF_upperleg;
    //    ... on joint LF_HAA
    aux = - pIn(AZ) / D_LF_hipassembly;
    Hi(LF_HAA,LF_HFE) = aux;
    pIn = xt.m_LF_hipassembly_X_trunk.trunk_XF_LF_hipassembly() * ( pIn + IA_LF_hipassembly.col(AZ) * aux );
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LF_HFE = phi0 * pIn;  // a_{trunk ↶ LF_HFE}
    Finv.col(LF_HFE) = - a__trunk_chain__by_LF_HFE;

    //
    // Joint LF_HAA ...
    //
    pIn = xt.m_LF_hipassembly_X_trunk.trunk_XF_LF_hipassembly() * T_LF_hipassembly;
    //    ... on the robot base
    Acceleration a__trunk_chain__by_LF_HAA = phi0 * pIn;  // a_{trunk ↶ LF_HAA}
    Finv.col(LF_HAA) = - a__trunk_chain__by_LF_HAA;



    // ------------------- //
    // Outward sweep start //
    // ------------------- //

    //
    // Joint LF_HAA ...
    //
    Hi(LF_HAA,LF_HAA) = 1/D_LF_hipassembly + T_LF_hipassembly.transpose() * (xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LF_HAA);
    //    ... affected by LF_HFE
    Acceleration a__LF_hipassembly_chain__by_LF_HFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LF_HFE;

    Hi(LF_HAA,LF_HFE) = Hi(LF_HAA,LF_HFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_LF_HFE;
    Hi(LF_HFE,LF_HAA) = Hi(LF_HAA,LF_HFE);

    a__LF_hipassembly_chain__by_LF_HFE(AZ) -= Hi(LF_HAA,LF_HFE);  // a_{LF_hipassembly ↶ LF_HFE}
    //    ... affected by LF_KFE
    Acceleration a__LF_hipassembly_chain__by_LF_KFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LF_KFE;

    Hi(LF_HAA,LF_KFE) = Hi(LF_HAA,LF_KFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_LF_KFE;
    Hi(LF_KFE,LF_HAA) = Hi(LF_HAA,LF_KFE);

    a__LF_hipassembly_chain__by_LF_KFE(AZ) -= Hi(LF_HAA,LF_KFE);  // a_{LF_hipassembly ↶ LF_KFE}
    //    ... affected by RF_HAA
    Acceleration a__LF_hipassembly_chain__by_RF_HAA = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_HAA;

    Hi(LF_HAA,RF_HAA) = Hi(LF_HAA,RF_HAA) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RF_HAA;
    Hi(RF_HAA,LF_HAA) = Hi(LF_HAA,RF_HAA);

    a__LF_hipassembly_chain__by_RF_HAA(AZ) -= Hi(LF_HAA,RF_HAA);  // a_{LF_hipassembly ↶ RF_HAA}
    //    ... affected by RF_HFE
    Acceleration a__LF_hipassembly_chain__by_RF_HFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_HFE;

    Hi(LF_HAA,RF_HFE) = Hi(LF_HAA,RF_HFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RF_HFE;
    Hi(RF_HFE,LF_HAA) = Hi(LF_HAA,RF_HFE);

    a__LF_hipassembly_chain__by_RF_HFE(AZ) -= Hi(LF_HAA,RF_HFE);  // a_{LF_hipassembly ↶ RF_HFE}
    //    ... affected by RF_KFE
    Acceleration a__LF_hipassembly_chain__by_RF_KFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_KFE;

    Hi(LF_HAA,RF_KFE) = Hi(LF_HAA,RF_KFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RF_KFE;
    Hi(RF_KFE,LF_HAA) = Hi(LF_HAA,RF_KFE);

    a__LF_hipassembly_chain__by_RF_KFE(AZ) -= Hi(LF_HAA,RF_KFE);  // a_{LF_hipassembly ↶ RF_KFE}
    //    ... affected by LH_HAA
    Acceleration a__LF_hipassembly_chain__by_LH_HAA = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HAA;

    Hi(LF_HAA,LH_HAA) = Hi(LF_HAA,LH_HAA) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,LF_HAA) = Hi(LF_HAA,LH_HAA);

    a__LF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(LF_HAA,LH_HAA);  // a_{LF_hipassembly ↶ LH_HAA}
    //    ... affected by LH_HFE
    Acceleration a__LF_hipassembly_chain__by_LH_HFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HFE;

    Hi(LF_HAA,LH_HFE) = Hi(LF_HAA,LH_HFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,LF_HAA) = Hi(LF_HAA,LH_HFE);

    a__LF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(LF_HAA,LH_HFE);  // a_{LF_hipassembly ↶ LH_HFE}
    //    ... affected by LH_KFE
    Acceleration a__LF_hipassembly_chain__by_LH_KFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_KFE;

    Hi(LF_HAA,LH_KFE) = Hi(LF_HAA,LH_KFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,LF_HAA) = Hi(LF_HAA,LH_KFE);

    a__LF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(LF_HAA,LH_KFE);  // a_{LF_hipassembly ↶ LH_KFE}
    //    ... affected by RH_HAA
    Acceleration a__LF_hipassembly_chain__by_RH_HAA = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HAA;

    Hi(LF_HAA,RH_HAA) = Hi(LF_HAA,RH_HAA) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LF_HAA) = Hi(LF_HAA,RH_HAA);

    a__LF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LF_HAA,RH_HAA);  // a_{LF_hipassembly ↶ RH_HAA}
    //    ... affected by RH_HFE
    Acceleration a__LF_hipassembly_chain__by_RH_HFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HFE;

    Hi(LF_HAA,RH_HFE) = Hi(LF_HAA,RH_HFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LF_HAA) = Hi(LF_HAA,RH_HFE);

    a__LF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LF_HAA,RH_HFE);  // a_{LF_hipassembly ↶ RH_HFE}
    //    ... affected by RH_KFE
    Acceleration a__LF_hipassembly_chain__by_RH_KFE = xt.m_LF_hipassembly_X_trunk.LF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_KFE;

    Hi(LF_HAA,RH_KFE) = Hi(LF_HAA,RH_KFE) + T_LF_hipassembly.transpose() * a__LF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LF_HAA) = Hi(LF_HAA,RH_KFE);

    a__LF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LF_HAA,RH_KFE);  // a_{LF_hipassembly ↶ RH_KFE}
    //
    // Joint LF_HFE ...
    //
    Hi(LF_HFE,LF_HFE) = 1/D_LF_upperleg + T_LF_upperleg.transpose() * (xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_LF_HFE);
    //    ... affected by LF_KFE
    a__LF_hipassembly_chain__by_LF_KFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_LF_KFE;

    Hi(LF_HFE,LF_KFE) = Hi(LF_HFE,LF_KFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_LF_KFE;
    Hi(LF_KFE,LF_HFE) = Hi(LF_HFE,LF_KFE);

    a__LF_hipassembly_chain__by_LF_KFE(AZ) -= Hi(LF_HFE,LF_KFE);  // a_{LF_upperleg ↶ LF_KFE}
    //    ... affected by RF_HAA
    a__LF_hipassembly_chain__by_RF_HAA = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RF_HAA;

    Hi(LF_HFE,RF_HAA) = Hi(LF_HFE,RF_HAA) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RF_HAA;
    Hi(RF_HAA,LF_HFE) = Hi(LF_HFE,RF_HAA);

    a__LF_hipassembly_chain__by_RF_HAA(AZ) -= Hi(LF_HFE,RF_HAA);  // a_{LF_upperleg ↶ RF_HAA}
    //    ... affected by RF_HFE
    a__LF_hipassembly_chain__by_RF_HFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RF_HFE;

    Hi(LF_HFE,RF_HFE) = Hi(LF_HFE,RF_HFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RF_HFE;
    Hi(RF_HFE,LF_HFE) = Hi(LF_HFE,RF_HFE);

    a__LF_hipassembly_chain__by_RF_HFE(AZ) -= Hi(LF_HFE,RF_HFE);  // a_{LF_upperleg ↶ RF_HFE}
    //    ... affected by RF_KFE
    a__LF_hipassembly_chain__by_RF_KFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RF_KFE;

    Hi(LF_HFE,RF_KFE) = Hi(LF_HFE,RF_KFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RF_KFE;
    Hi(RF_KFE,LF_HFE) = Hi(LF_HFE,RF_KFE);

    a__LF_hipassembly_chain__by_RF_KFE(AZ) -= Hi(LF_HFE,RF_KFE);  // a_{LF_upperleg ↶ RF_KFE}
    //    ... affected by LH_HAA
    a__LF_hipassembly_chain__by_LH_HAA = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_LH_HAA;

    Hi(LF_HFE,LH_HAA) = Hi(LF_HFE,LH_HAA) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,LF_HFE) = Hi(LF_HFE,LH_HAA);

    a__LF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(LF_HFE,LH_HAA);  // a_{LF_upperleg ↶ LH_HAA}
    //    ... affected by LH_HFE
    a__LF_hipassembly_chain__by_LH_HFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_LH_HFE;

    Hi(LF_HFE,LH_HFE) = Hi(LF_HFE,LH_HFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,LF_HFE) = Hi(LF_HFE,LH_HFE);

    a__LF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(LF_HFE,LH_HFE);  // a_{LF_upperleg ↶ LH_HFE}
    //    ... affected by LH_KFE
    a__LF_hipassembly_chain__by_LH_KFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_LH_KFE;

    Hi(LF_HFE,LH_KFE) = Hi(LF_HFE,LH_KFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,LF_HFE) = Hi(LF_HFE,LH_KFE);

    a__LF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(LF_HFE,LH_KFE);  // a_{LF_upperleg ↶ LH_KFE}
    //    ... affected by RH_HAA
    a__LF_hipassembly_chain__by_RH_HAA = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RH_HAA;

    Hi(LF_HFE,RH_HAA) = Hi(LF_HFE,RH_HAA) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LF_HFE) = Hi(LF_HFE,RH_HAA);

    a__LF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LF_HFE,RH_HAA);  // a_{LF_upperleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__LF_hipassembly_chain__by_RH_HFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RH_HFE;

    Hi(LF_HFE,RH_HFE) = Hi(LF_HFE,RH_HFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LF_HFE) = Hi(LF_HFE,RH_HFE);

    a__LF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LF_HFE,RH_HFE);  // a_{LF_upperleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__LF_hipassembly_chain__by_RH_KFE = xt.m_LF_upperleg_X_LF_hipassembly.LF_upperleg_XM_LF_hipassembly() * a__LF_hipassembly_chain__by_RH_KFE;

    Hi(LF_HFE,RH_KFE) = Hi(LF_HFE,RH_KFE) + T_LF_upperleg.transpose() * a__LF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LF_HFE) = Hi(LF_HFE,RH_KFE);

    a__LF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LF_HFE,RH_KFE);  // a_{LF_upperleg ↶ RH_KFE}
    //
    // Joint LF_KFE ...
    //
    Hi(LF_KFE,LF_KFE) = 1/D_LF_lowerleg + T_LF_lowerleg.transpose() * (xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_LF_KFE);
    //    ... affected by RF_HAA
    a__LF_hipassembly_chain__by_RF_HAA = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RF_HAA;

    Hi(LF_KFE,RF_HAA) = Hi(LF_KFE,RF_HAA) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RF_HAA;
    Hi(RF_HAA,LF_KFE) = Hi(LF_KFE,RF_HAA);

    a__LF_hipassembly_chain__by_RF_HAA(AZ) -= Hi(LF_KFE,RF_HAA);  // a_{LF_lowerleg ↶ RF_HAA}
    //    ... affected by RF_HFE
    a__LF_hipassembly_chain__by_RF_HFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RF_HFE;

    Hi(LF_KFE,RF_HFE) = Hi(LF_KFE,RF_HFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RF_HFE;
    Hi(RF_HFE,LF_KFE) = Hi(LF_KFE,RF_HFE);

    a__LF_hipassembly_chain__by_RF_HFE(AZ) -= Hi(LF_KFE,RF_HFE);  // a_{LF_lowerleg ↶ RF_HFE}
    //    ... affected by RF_KFE
    a__LF_hipassembly_chain__by_RF_KFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RF_KFE;

    Hi(LF_KFE,RF_KFE) = Hi(LF_KFE,RF_KFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RF_KFE;
    Hi(RF_KFE,LF_KFE) = Hi(LF_KFE,RF_KFE);

    a__LF_hipassembly_chain__by_RF_KFE(AZ) -= Hi(LF_KFE,RF_KFE);  // a_{LF_lowerleg ↶ RF_KFE}
    //    ... affected by LH_HAA
    a__LF_hipassembly_chain__by_LH_HAA = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_LH_HAA;

    Hi(LF_KFE,LH_HAA) = Hi(LF_KFE,LH_HAA) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,LF_KFE) = Hi(LF_KFE,LH_HAA);

    a__LF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(LF_KFE,LH_HAA);  // a_{LF_lowerleg ↶ LH_HAA}
    //    ... affected by LH_HFE
    a__LF_hipassembly_chain__by_LH_HFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_LH_HFE;

    Hi(LF_KFE,LH_HFE) = Hi(LF_KFE,LH_HFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,LF_KFE) = Hi(LF_KFE,LH_HFE);

    a__LF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(LF_KFE,LH_HFE);  // a_{LF_lowerleg ↶ LH_HFE}
    //    ... affected by LH_KFE
    a__LF_hipassembly_chain__by_LH_KFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_LH_KFE;

    Hi(LF_KFE,LH_KFE) = Hi(LF_KFE,LH_KFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,LF_KFE) = Hi(LF_KFE,LH_KFE);

    a__LF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(LF_KFE,LH_KFE);  // a_{LF_lowerleg ↶ LH_KFE}
    //    ... affected by RH_HAA
    a__LF_hipassembly_chain__by_RH_HAA = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RH_HAA;

    Hi(LF_KFE,RH_HAA) = Hi(LF_KFE,RH_HAA) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LF_KFE) = Hi(LF_KFE,RH_HAA);

    a__LF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LF_KFE,RH_HAA);  // a_{LF_lowerleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__LF_hipassembly_chain__by_RH_HFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RH_HFE;

    Hi(LF_KFE,RH_HFE) = Hi(LF_KFE,RH_HFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LF_KFE) = Hi(LF_KFE,RH_HFE);

    a__LF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LF_KFE,RH_HFE);  // a_{LF_lowerleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__LF_hipassembly_chain__by_RH_KFE = xt.m_LF_lowerleg_X_LF_upperleg.LF_lowerleg_XM_LF_upperleg() * a__LF_hipassembly_chain__by_RH_KFE;

    Hi(LF_KFE,RH_KFE) = Hi(LF_KFE,RH_KFE) + T_LF_lowerleg.transpose() * a__LF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LF_KFE) = Hi(LF_KFE,RH_KFE);

    a__LF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LF_KFE,RH_KFE);  // a_{LF_lowerleg ↶ RH_KFE}
    //
    // Joint RF_HAA ...
    //
    Hi(RF_HAA,RF_HAA) = 1/D_RF_hipassembly + T_RF_hipassembly.transpose() * (xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_HAA);
    //    ... affected by RF_HFE
    Acceleration a__RF_hipassembly_chain__by_RF_HFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_HFE;

    Hi(RF_HAA,RF_HFE) = Hi(RF_HAA,RF_HFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_RF_HFE;
    Hi(RF_HFE,RF_HAA) = Hi(RF_HAA,RF_HFE);

    a__RF_hipassembly_chain__by_RF_HFE(AZ) -= Hi(RF_HAA,RF_HFE);  // a_{RF_hipassembly ↶ RF_HFE}
    //    ... affected by RF_KFE
    Acceleration a__RF_hipassembly_chain__by_RF_KFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RF_KFE;

    Hi(RF_HAA,RF_KFE) = Hi(RF_HAA,RF_KFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_RF_KFE;
    Hi(RF_KFE,RF_HAA) = Hi(RF_HAA,RF_KFE);

    a__RF_hipassembly_chain__by_RF_KFE(AZ) -= Hi(RF_HAA,RF_KFE);  // a_{RF_hipassembly ↶ RF_KFE}
    //    ... affected by LH_HAA
    Acceleration a__RF_hipassembly_chain__by_LH_HAA = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HAA;

    Hi(RF_HAA,LH_HAA) = Hi(RF_HAA,LH_HAA) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,RF_HAA) = Hi(RF_HAA,LH_HAA);

    a__RF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(RF_HAA,LH_HAA);  // a_{RF_hipassembly ↶ LH_HAA}
    //    ... affected by LH_HFE
    Acceleration a__RF_hipassembly_chain__by_LH_HFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HFE;

    Hi(RF_HAA,LH_HFE) = Hi(RF_HAA,LH_HFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,RF_HAA) = Hi(RF_HAA,LH_HFE);

    a__RF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(RF_HAA,LH_HFE);  // a_{RF_hipassembly ↶ LH_HFE}
    //    ... affected by LH_KFE
    Acceleration a__RF_hipassembly_chain__by_LH_KFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_LH_KFE;

    Hi(RF_HAA,LH_KFE) = Hi(RF_HAA,LH_KFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,RF_HAA) = Hi(RF_HAA,LH_KFE);

    a__RF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(RF_HAA,LH_KFE);  // a_{RF_hipassembly ↶ LH_KFE}
    //    ... affected by RH_HAA
    Acceleration a__RF_hipassembly_chain__by_RH_HAA = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HAA;

    Hi(RF_HAA,RH_HAA) = Hi(RF_HAA,RH_HAA) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,RF_HAA) = Hi(RF_HAA,RH_HAA);

    a__RF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(RF_HAA,RH_HAA);  // a_{RF_hipassembly ↶ RH_HAA}
    //    ... affected by RH_HFE
    Acceleration a__RF_hipassembly_chain__by_RH_HFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HFE;

    Hi(RF_HAA,RH_HFE) = Hi(RF_HAA,RH_HFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,RF_HAA) = Hi(RF_HAA,RH_HFE);

    a__RF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(RF_HAA,RH_HFE);  // a_{RF_hipassembly ↶ RH_HFE}
    //    ... affected by RH_KFE
    Acceleration a__RF_hipassembly_chain__by_RH_KFE = xt.m_RF_hipassembly_X_trunk.RF_hipassembly_XM_trunk() * a__trunk_chain__by_RH_KFE;

    Hi(RF_HAA,RH_KFE) = Hi(RF_HAA,RH_KFE) + T_RF_hipassembly.transpose() * a__RF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,RF_HAA) = Hi(RF_HAA,RH_KFE);

    a__RF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(RF_HAA,RH_KFE);  // a_{RF_hipassembly ↶ RH_KFE}
    //
    // Joint RF_HFE ...
    //
    Hi(RF_HFE,RF_HFE) = 1/D_RF_upperleg + T_RF_upperleg.transpose() * (xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_RF_HFE);
    //    ... affected by RF_KFE
    a__RF_hipassembly_chain__by_RF_KFE = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_RF_KFE;

    Hi(RF_HFE,RF_KFE) = Hi(RF_HFE,RF_KFE) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_RF_KFE;
    Hi(RF_KFE,RF_HFE) = Hi(RF_HFE,RF_KFE);

    a__RF_hipassembly_chain__by_RF_KFE(AZ) -= Hi(RF_HFE,RF_KFE);  // a_{RF_upperleg ↶ RF_KFE}
    //    ... affected by LH_HAA
    a__RF_hipassembly_chain__by_LH_HAA = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_LH_HAA;

    Hi(RF_HFE,LH_HAA) = Hi(RF_HFE,LH_HAA) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,RF_HFE) = Hi(RF_HFE,LH_HAA);

    a__RF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(RF_HFE,LH_HAA);  // a_{RF_upperleg ↶ LH_HAA}
    //    ... affected by LH_HFE
    a__RF_hipassembly_chain__by_LH_HFE = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_LH_HFE;

    Hi(RF_HFE,LH_HFE) = Hi(RF_HFE,LH_HFE) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,RF_HFE) = Hi(RF_HFE,LH_HFE);

    a__RF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(RF_HFE,LH_HFE);  // a_{RF_upperleg ↶ LH_HFE}
    //    ... affected by LH_KFE
    a__RF_hipassembly_chain__by_LH_KFE = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_LH_KFE;

    Hi(RF_HFE,LH_KFE) = Hi(RF_HFE,LH_KFE) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,RF_HFE) = Hi(RF_HFE,LH_KFE);

    a__RF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(RF_HFE,LH_KFE);  // a_{RF_upperleg ↶ LH_KFE}
    //    ... affected by RH_HAA
    a__RF_hipassembly_chain__by_RH_HAA = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_RH_HAA;

    Hi(RF_HFE,RH_HAA) = Hi(RF_HFE,RH_HAA) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,RF_HFE) = Hi(RF_HFE,RH_HAA);

    a__RF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(RF_HFE,RH_HAA);  // a_{RF_upperleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__RF_hipassembly_chain__by_RH_HFE = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_RH_HFE;

    Hi(RF_HFE,RH_HFE) = Hi(RF_HFE,RH_HFE) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,RF_HFE) = Hi(RF_HFE,RH_HFE);

    a__RF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(RF_HFE,RH_HFE);  // a_{RF_upperleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__RF_hipassembly_chain__by_RH_KFE = xt.m_RF_upperleg_X_RF_hipassembly.RF_upperleg_XM_RF_hipassembly() * a__RF_hipassembly_chain__by_RH_KFE;

    Hi(RF_HFE,RH_KFE) = Hi(RF_HFE,RH_KFE) + T_RF_upperleg.transpose() * a__RF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,RF_HFE) = Hi(RF_HFE,RH_KFE);

    a__RF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(RF_HFE,RH_KFE);  // a_{RF_upperleg ↶ RH_KFE}
    //
    // Joint RF_KFE ...
    //
    Hi(RF_KFE,RF_KFE) = 1/D_RF_lowerleg + T_RF_lowerleg.transpose() * (xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_RF_KFE);
    //    ... affected by LH_HAA
    a__RF_hipassembly_chain__by_LH_HAA = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_LH_HAA;

    Hi(RF_KFE,LH_HAA) = Hi(RF_KFE,LH_HAA) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_LH_HAA;
    Hi(LH_HAA,RF_KFE) = Hi(RF_KFE,LH_HAA);

    a__RF_hipassembly_chain__by_LH_HAA(AZ) -= Hi(RF_KFE,LH_HAA);  // a_{RF_lowerleg ↶ LH_HAA}
    //    ... affected by LH_HFE
    a__RF_hipassembly_chain__by_LH_HFE = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_LH_HFE;

    Hi(RF_KFE,LH_HFE) = Hi(RF_KFE,LH_HFE) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,RF_KFE) = Hi(RF_KFE,LH_HFE);

    a__RF_hipassembly_chain__by_LH_HFE(AZ) -= Hi(RF_KFE,LH_HFE);  // a_{RF_lowerleg ↶ LH_HFE}
    //    ... affected by LH_KFE
    a__RF_hipassembly_chain__by_LH_KFE = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_LH_KFE;

    Hi(RF_KFE,LH_KFE) = Hi(RF_KFE,LH_KFE) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,RF_KFE) = Hi(RF_KFE,LH_KFE);

    a__RF_hipassembly_chain__by_LH_KFE(AZ) -= Hi(RF_KFE,LH_KFE);  // a_{RF_lowerleg ↶ LH_KFE}
    //    ... affected by RH_HAA
    a__RF_hipassembly_chain__by_RH_HAA = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_RH_HAA;

    Hi(RF_KFE,RH_HAA) = Hi(RF_KFE,RH_HAA) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,RF_KFE) = Hi(RF_KFE,RH_HAA);

    a__RF_hipassembly_chain__by_RH_HAA(AZ) -= Hi(RF_KFE,RH_HAA);  // a_{RF_lowerleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__RF_hipassembly_chain__by_RH_HFE = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_RH_HFE;

    Hi(RF_KFE,RH_HFE) = Hi(RF_KFE,RH_HFE) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,RF_KFE) = Hi(RF_KFE,RH_HFE);

    a__RF_hipassembly_chain__by_RH_HFE(AZ) -= Hi(RF_KFE,RH_HFE);  // a_{RF_lowerleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__RF_hipassembly_chain__by_RH_KFE = xt.m_RF_lowerleg_X_RF_upperleg.RF_lowerleg_XM_RF_upperleg() * a__RF_hipassembly_chain__by_RH_KFE;

    Hi(RF_KFE,RH_KFE) = Hi(RF_KFE,RH_KFE) + T_RF_lowerleg.transpose() * a__RF_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,RF_KFE) = Hi(RF_KFE,RH_KFE);

    a__RF_hipassembly_chain__by_RH_KFE(AZ) -= Hi(RF_KFE,RH_KFE);  // a_{RF_lowerleg ↶ RH_KFE}
    //
    // Joint LH_HAA ...
    //
    Hi(LH_HAA,LH_HAA) = 1/D_LH_hipassembly + T_LH_hipassembly.transpose() * (xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HAA);
    //    ... affected by LH_HFE
    Acceleration a__LH_hipassembly_chain__by_LH_HFE = xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_LH_HFE;

    Hi(LH_HAA,LH_HFE) = Hi(LH_HAA,LH_HFE) + T_LH_hipassembly.transpose() * a__LH_hipassembly_chain__by_LH_HFE;
    Hi(LH_HFE,LH_HAA) = Hi(LH_HAA,LH_HFE);

    a__LH_hipassembly_chain__by_LH_HFE(AZ) -= Hi(LH_HAA,LH_HFE);  // a_{LH_hipassembly ↶ LH_HFE}
    //    ... affected by LH_KFE
    Acceleration a__LH_hipassembly_chain__by_LH_KFE = xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_LH_KFE;

    Hi(LH_HAA,LH_KFE) = Hi(LH_HAA,LH_KFE) + T_LH_hipassembly.transpose() * a__LH_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,LH_HAA) = Hi(LH_HAA,LH_KFE);

    a__LH_hipassembly_chain__by_LH_KFE(AZ) -= Hi(LH_HAA,LH_KFE);  // a_{LH_hipassembly ↶ LH_KFE}
    //    ... affected by RH_HAA
    Acceleration a__LH_hipassembly_chain__by_RH_HAA = xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HAA;

    Hi(LH_HAA,RH_HAA) = Hi(LH_HAA,RH_HAA) + T_LH_hipassembly.transpose() * a__LH_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LH_HAA) = Hi(LH_HAA,RH_HAA);

    a__LH_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LH_HAA,RH_HAA);  // a_{LH_hipassembly ↶ RH_HAA}
    //    ... affected by RH_HFE
    Acceleration a__LH_hipassembly_chain__by_RH_HFE = xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HFE;

    Hi(LH_HAA,RH_HFE) = Hi(LH_HAA,RH_HFE) + T_LH_hipassembly.transpose() * a__LH_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LH_HAA) = Hi(LH_HAA,RH_HFE);

    a__LH_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LH_HAA,RH_HFE);  // a_{LH_hipassembly ↶ RH_HFE}
    //    ... affected by RH_KFE
    Acceleration a__LH_hipassembly_chain__by_RH_KFE = xt.m_LH_hipassembly_X_trunk.LH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_KFE;

    Hi(LH_HAA,RH_KFE) = Hi(LH_HAA,RH_KFE) + T_LH_hipassembly.transpose() * a__LH_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LH_HAA) = Hi(LH_HAA,RH_KFE);

    a__LH_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LH_HAA,RH_KFE);  // a_{LH_hipassembly ↶ RH_KFE}
    //
    // Joint LH_HFE ...
    //
    Hi(LH_HFE,LH_HFE) = 1/D_LH_upperleg + T_LH_upperleg.transpose() * (xt.m_LH_upperleg_X_LH_hipassembly.LH_upperleg_XM_LH_hipassembly() * a__LH_hipassembly_chain__by_LH_HFE);
    //    ... affected by LH_KFE
    a__LH_hipassembly_chain__by_LH_KFE = xt.m_LH_upperleg_X_LH_hipassembly.LH_upperleg_XM_LH_hipassembly() * a__LH_hipassembly_chain__by_LH_KFE;

    Hi(LH_HFE,LH_KFE) = Hi(LH_HFE,LH_KFE) + T_LH_upperleg.transpose() * a__LH_hipassembly_chain__by_LH_KFE;
    Hi(LH_KFE,LH_HFE) = Hi(LH_HFE,LH_KFE);

    a__LH_hipassembly_chain__by_LH_KFE(AZ) -= Hi(LH_HFE,LH_KFE);  // a_{LH_upperleg ↶ LH_KFE}
    //    ... affected by RH_HAA
    a__LH_hipassembly_chain__by_RH_HAA = xt.m_LH_upperleg_X_LH_hipassembly.LH_upperleg_XM_LH_hipassembly() * a__LH_hipassembly_chain__by_RH_HAA;

    Hi(LH_HFE,RH_HAA) = Hi(LH_HFE,RH_HAA) + T_LH_upperleg.transpose() * a__LH_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LH_HFE) = Hi(LH_HFE,RH_HAA);

    a__LH_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LH_HFE,RH_HAA);  // a_{LH_upperleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__LH_hipassembly_chain__by_RH_HFE = xt.m_LH_upperleg_X_LH_hipassembly.LH_upperleg_XM_LH_hipassembly() * a__LH_hipassembly_chain__by_RH_HFE;

    Hi(LH_HFE,RH_HFE) = Hi(LH_HFE,RH_HFE) + T_LH_upperleg.transpose() * a__LH_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LH_HFE) = Hi(LH_HFE,RH_HFE);

    a__LH_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LH_HFE,RH_HFE);  // a_{LH_upperleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__LH_hipassembly_chain__by_RH_KFE = xt.m_LH_upperleg_X_LH_hipassembly.LH_upperleg_XM_LH_hipassembly() * a__LH_hipassembly_chain__by_RH_KFE;

    Hi(LH_HFE,RH_KFE) = Hi(LH_HFE,RH_KFE) + T_LH_upperleg.transpose() * a__LH_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LH_HFE) = Hi(LH_HFE,RH_KFE);

    a__LH_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LH_HFE,RH_KFE);  // a_{LH_upperleg ↶ RH_KFE}
    //
    // Joint LH_KFE ...
    //
    Hi(LH_KFE,LH_KFE) = 1/D_LH_lowerleg + T_LH_lowerleg.transpose() * (xt.m_LH_lowerleg_X_LH_upperleg.LH_lowerleg_XM_LH_upperleg() * a__LH_hipassembly_chain__by_LH_KFE);
    //    ... affected by RH_HAA
    a__LH_hipassembly_chain__by_RH_HAA = xt.m_LH_lowerleg_X_LH_upperleg.LH_lowerleg_XM_LH_upperleg() * a__LH_hipassembly_chain__by_RH_HAA;

    Hi(LH_KFE,RH_HAA) = Hi(LH_KFE,RH_HAA) + T_LH_lowerleg.transpose() * a__LH_hipassembly_chain__by_RH_HAA;
    Hi(RH_HAA,LH_KFE) = Hi(LH_KFE,RH_HAA);

    a__LH_hipassembly_chain__by_RH_HAA(AZ) -= Hi(LH_KFE,RH_HAA);  // a_{LH_lowerleg ↶ RH_HAA}
    //    ... affected by RH_HFE
    a__LH_hipassembly_chain__by_RH_HFE = xt.m_LH_lowerleg_X_LH_upperleg.LH_lowerleg_XM_LH_upperleg() * a__LH_hipassembly_chain__by_RH_HFE;

    Hi(LH_KFE,RH_HFE) = Hi(LH_KFE,RH_HFE) + T_LH_lowerleg.transpose() * a__LH_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,LH_KFE) = Hi(LH_KFE,RH_HFE);

    a__LH_hipassembly_chain__by_RH_HFE(AZ) -= Hi(LH_KFE,RH_HFE);  // a_{LH_lowerleg ↶ RH_HFE}
    //    ... affected by RH_KFE
    a__LH_hipassembly_chain__by_RH_KFE = xt.m_LH_lowerleg_X_LH_upperleg.LH_lowerleg_XM_LH_upperleg() * a__LH_hipassembly_chain__by_RH_KFE;

    Hi(LH_KFE,RH_KFE) = Hi(LH_KFE,RH_KFE) + T_LH_lowerleg.transpose() * a__LH_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,LH_KFE) = Hi(LH_KFE,RH_KFE);

    a__LH_hipassembly_chain__by_RH_KFE(AZ) -= Hi(LH_KFE,RH_KFE);  // a_{LH_lowerleg ↶ RH_KFE}
    //
    // Joint RH_HAA ...
    //
    Hi(RH_HAA,RH_HAA) = 1/D_RH_hipassembly + T_RH_hipassembly.transpose() * (xt.m_RH_hipassembly_X_trunk.RH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HAA);
    //    ... affected by RH_HFE
    Acceleration a__RH_hipassembly_chain__by_RH_HFE = xt.m_RH_hipassembly_X_trunk.RH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_HFE;

    Hi(RH_HAA,RH_HFE) = Hi(RH_HAA,RH_HFE) + T_RH_hipassembly.transpose() * a__RH_hipassembly_chain__by_RH_HFE;
    Hi(RH_HFE,RH_HAA) = Hi(RH_HAA,RH_HFE);

    a__RH_hipassembly_chain__by_RH_HFE(AZ) -= Hi(RH_HAA,RH_HFE);  // a_{RH_hipassembly ↶ RH_HFE}
    //    ... affected by RH_KFE
    Acceleration a__RH_hipassembly_chain__by_RH_KFE = xt.m_RH_hipassembly_X_trunk.RH_hipassembly_XM_trunk() * a__trunk_chain__by_RH_KFE;

    Hi(RH_HAA,RH_KFE) = Hi(RH_HAA,RH_KFE) + T_RH_hipassembly.transpose() * a__RH_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,RH_HAA) = Hi(RH_HAA,RH_KFE);

    a__RH_hipassembly_chain__by_RH_KFE(AZ) -= Hi(RH_HAA,RH_KFE);  // a_{RH_hipassembly ↶ RH_KFE}
    //
    // Joint RH_HFE ...
    //
    Hi(RH_HFE,RH_HFE) = 1/D_RH_upperleg + T_RH_upperleg.transpose() * (xt.m_RH_upperleg_X_RH_hipassembly.RH_upperleg_XM_RH_hipassembly() * a__RH_hipassembly_chain__by_RH_HFE);
    //    ... affected by RH_KFE
    a__RH_hipassembly_chain__by_RH_KFE = xt.m_RH_upperleg_X_RH_hipassembly.RH_upperleg_XM_RH_hipassembly() * a__RH_hipassembly_chain__by_RH_KFE;

    Hi(RH_HFE,RH_KFE) = Hi(RH_HFE,RH_KFE) + T_RH_upperleg.transpose() * a__RH_hipassembly_chain__by_RH_KFE;
    Hi(RH_KFE,RH_HFE) = Hi(RH_HFE,RH_KFE);

    a__RH_hipassembly_chain__by_RH_KFE(AZ) -= Hi(RH_HFE,RH_KFE);  // a_{RH_upperleg ↶ RH_KFE}
    //
    // Joint RH_KFE ...
    //
    Hi(RH_KFE,RH_KFE) = 1/D_RH_lowerleg + T_RH_lowerleg.transpose() * (xt.m_RH_lowerleg_X_RH_upperleg.RH_lowerleg_XM_RH_upperleg() * a__RH_hipassembly_chain__by_RH_KFE);
}

