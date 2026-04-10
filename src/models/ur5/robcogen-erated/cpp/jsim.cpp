#include "jsim.h"

#include <iit/rbd/robcogen_commons.h>


//Implementation of default constructor

ur5::rcg2::JSIM::JSIM(const InertiaProperties& ip, Transforms& xt) :
    ip(ip),
    xt( xt ),
    Ic_wrist_3(ip.getTensor_wrist_3())
{
    //Initialize the matrix itself
    this->setZero();
    this->L.setZero();
    this->Linv.setZero();
}

#define DATA this->operator()


const ur5::rcg2::JSIM& ur5::rcg2::JSIM::update(const JState_t& state)
{
    using namespace iit::rbd;
    Force F;

    // Precomputes only once the coordinate transforms:
    xt.m_upper_arm_X_shoulder(state);
    xt.m_forearm_X_upper_arm(state);
    xt.m_wrist_1_X_forearm(state);
    xt.m_wrist_2_X_wrist_1(state);
    xt.m_wrist_3_X_wrist_2(state);

    // Initializes the composite inertia tensors
    Ic_shoulder = ip.getTensor_shoulder();
    Ic_upper_arm = ip.getTensor_upper_arm();
    Ic_forearm = ip.getTensor_forearm();
    Ic_wrist_1 = ip.getTensor_wrist_1();
    Ic_wrist_2 = ip.getTensor_wrist_2();

    // "Bottom-up" loop to update the inertia-composite property of each link, for the current configuration
    // Link wrist_3:
    transformInertia<Scalar>(Ic_wrist_3, xt.m_wrist_3_X_wrist_2.ct, Ic_spare);
    Ic_wrist_2 += Ic_spare;

    F = Ic_wrist_3.col(AZ);
    DATA(wr3, wr3) = F(AZ);

    F = xt.m_wrist_3_X_wrist_2.wrist_2_XF_wrist_3() * F;
    DATA(wr3, wr2) = DATA(wr2, wr3) = F(AZ);
    F = xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * F;
    DATA(wr3, wr1) = DATA(wr1, wr3) = F(AZ);
    F = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * F;
    DATA(wr3, elbow) = DATA(elbow, wr3) = F(AZ);
    F = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * F;
    DATA(wr3, shoulder_lift) = DATA(shoulder_lift, wr3) = F(AZ);
    F = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * F;
    DATA(wr3, shoulder_pan) = DATA(shoulder_pan, wr3) = F(AZ);

    // Link wrist_2:
    transformInertia<Scalar>(Ic_wrist_2, xt.m_wrist_2_X_wrist_1.ct, Ic_spare);
    Ic_wrist_1 += Ic_spare;

    F = Ic_wrist_2.col(AZ);
    DATA(wr2, wr2) = F(AZ);

    F = xt.m_wrist_2_X_wrist_1.wrist_1_XF_wrist_2() * F;
    DATA(wr2, wr1) = DATA(wr1, wr2) = F(AZ);
    F = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * F;
    DATA(wr2, elbow) = DATA(elbow, wr2) = F(AZ);
    F = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * F;
    DATA(wr2, shoulder_lift) = DATA(shoulder_lift, wr2) = F(AZ);
    F = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * F;
    DATA(wr2, shoulder_pan) = DATA(shoulder_pan, wr2) = F(AZ);

    // Link wrist_1:
    transformInertia<Scalar>(Ic_wrist_1, xt.m_wrist_1_X_forearm.ct, Ic_spare);
    Ic_forearm += Ic_spare;

    F = Ic_wrist_1.col(AZ);
    DATA(wr1, wr1) = F(AZ);

    F = xt.m_wrist_1_X_forearm.forearm_XF_wrist_1() * F;
    DATA(wr1, elbow) = DATA(elbow, wr1) = F(AZ);
    F = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * F;
    DATA(wr1, shoulder_lift) = DATA(shoulder_lift, wr1) = F(AZ);
    F = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * F;
    DATA(wr1, shoulder_pan) = DATA(shoulder_pan, wr1) = F(AZ);

    // Link forearm:
    transformInertia<Scalar>(Ic_forearm, xt.m_forearm_X_upper_arm.ct, Ic_spare);
    Ic_upper_arm += Ic_spare;

    F = Ic_forearm.col(AZ);
    DATA(elbow, elbow) = F(AZ);

    F = xt.m_forearm_X_upper_arm.upper_arm_XF_forearm() * F;
    DATA(elbow, shoulder_lift) = DATA(shoulder_lift, elbow) = F(AZ);
    F = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * F;
    DATA(elbow, shoulder_pan) = DATA(shoulder_pan, elbow) = F(AZ);

    // Link upper_arm:
    transformInertia<Scalar>(Ic_upper_arm, xt.m_upper_arm_X_shoulder.ct, Ic_spare);
    Ic_shoulder += Ic_spare;

    F = Ic_upper_arm.col(AZ);
    DATA(shoulder_lift, shoulder_lift) = F(AZ);

    F = xt.m_upper_arm_X_shoulder.shoulder_XF_upper_arm() * F;
    DATA(shoulder_lift, shoulder_pan) = DATA(shoulder_pan, shoulder_lift) = F(AZ);

    // Link shoulder:

    F = Ic_shoulder.col(AZ);
    DATA(shoulder_pan, shoulder_pan) = F(AZ);



    return *this;
}



void ur5::rcg2::JSIM::computeL()
{
    // Joint wr3, index wr3
    L(wr3, wr3) = ScalarTraits::sqrt( DATA(wr3, wr3) );
    L(wr3, wr2) = DATA(wr3, wr2) / L(wr3, wr3);
    L(wr3, wr1) = DATA(wr3, wr1) / L(wr3, wr3);
    L(wr3, elbow) = DATA(wr3, elbow) / L(wr3, wr3);
    L(wr3, shoulder_lift) = DATA(wr3, shoulder_lift) / L(wr3, wr3);
    L(wr3, shoulder_pan) = DATA(wr3, shoulder_pan) / L(wr3, wr3);
    L(wr2, wr2) = DATA(wr2, wr2) - L(wr3, wr2) * L(wr3, wr2);
    L(wr2, wr1) = DATA(wr2, wr1) - L(wr3, wr2) * L(wr3, wr1);
    L(wr2, elbow) = DATA(wr2, elbow) - L(wr3, wr2) * L(wr3, elbow);
    L(wr2, shoulder_lift) = DATA(wr2, shoulder_lift) - L(wr3, wr2) * L(wr3, shoulder_lift);
    L(wr2, shoulder_pan) = DATA(wr2, shoulder_pan) - L(wr3, wr2) * L(wr3, shoulder_pan);
    L(wr1, wr1) = DATA(wr1, wr1) - L(wr3, wr1) * L(wr3, wr1);
    L(wr1, elbow) = DATA(wr1, elbow) - L(wr3, wr1) * L(wr3, elbow);
    L(wr1, shoulder_lift) = DATA(wr1, shoulder_lift) - L(wr3, wr1) * L(wr3, shoulder_lift);
    L(wr1, shoulder_pan) = DATA(wr1, shoulder_pan) - L(wr3, wr1) * L(wr3, shoulder_pan);
    L(elbow, elbow) = DATA(elbow, elbow) - L(wr3, elbow) * L(wr3, elbow);
    L(elbow, shoulder_lift) = DATA(elbow, shoulder_lift) - L(wr3, elbow) * L(wr3, shoulder_lift);
    L(elbow, shoulder_pan) = DATA(elbow, shoulder_pan) - L(wr3, elbow) * L(wr3, shoulder_pan);
    L(shoulder_lift, shoulder_lift) = DATA(shoulder_lift, shoulder_lift) - L(wr3, shoulder_lift) * L(wr3, shoulder_lift);
    L(shoulder_lift, shoulder_pan) = DATA(shoulder_lift, shoulder_pan) - L(wr3, shoulder_lift) * L(wr3, shoulder_pan);
    L(shoulder_pan, shoulder_pan) = DATA(shoulder_pan, shoulder_pan) - L(wr3, shoulder_pan) * L(wr3, shoulder_pan);

    // Joint wr2, index wr2
    L(wr2, wr2) = ScalarTraits::sqrt( L(wr2, wr2) );
    L(wr2, wr1) /= L(wr2, wr2);
    L(wr2, elbow) /= L(wr2, wr2);
    L(wr2, shoulder_lift) /= L(wr2, wr2);
    L(wr2, shoulder_pan) /= L(wr2, wr2);
    L(wr1, wr1) -= L(wr2, wr1) * L(wr2, wr1);
    L(wr1, elbow) -= L(wr2, wr1) * L(wr2, elbow);
    L(wr1, shoulder_lift) -= L(wr2, wr1) * L(wr2, shoulder_lift);
    L(wr1, shoulder_pan) -= L(wr2, wr1) * L(wr2, shoulder_pan);
    L(elbow, elbow) -= L(wr2, elbow) * L(wr2, elbow);
    L(elbow, shoulder_lift) -= L(wr2, elbow) * L(wr2, shoulder_lift);
    L(elbow, shoulder_pan) -= L(wr2, elbow) * L(wr2, shoulder_pan);
    L(shoulder_lift, shoulder_lift) -= L(wr2, shoulder_lift) * L(wr2, shoulder_lift);
    L(shoulder_lift, shoulder_pan) -= L(wr2, shoulder_lift) * L(wr2, shoulder_pan);
    L(shoulder_pan, shoulder_pan) -= L(wr2, shoulder_pan) * L(wr2, shoulder_pan);

    // Joint wr1, index wr1
    L(wr1, wr1) = ScalarTraits::sqrt( L(wr1, wr1) );
    L(wr1, elbow) /= L(wr1, wr1);
    L(wr1, shoulder_lift) /= L(wr1, wr1);
    L(wr1, shoulder_pan) /= L(wr1, wr1);
    L(elbow, elbow) -= L(wr1, elbow) * L(wr1, elbow);
    L(elbow, shoulder_lift) -= L(wr1, elbow) * L(wr1, shoulder_lift);
    L(elbow, shoulder_pan) -= L(wr1, elbow) * L(wr1, shoulder_pan);
    L(shoulder_lift, shoulder_lift) -= L(wr1, shoulder_lift) * L(wr1, shoulder_lift);
    L(shoulder_lift, shoulder_pan) -= L(wr1, shoulder_lift) * L(wr1, shoulder_pan);
    L(shoulder_pan, shoulder_pan) -= L(wr1, shoulder_pan) * L(wr1, shoulder_pan);

    // Joint elbow, index elbow
    L(elbow, elbow) = ScalarTraits::sqrt( L(elbow, elbow) );
    L(elbow, shoulder_lift) /= L(elbow, elbow);
    L(elbow, shoulder_pan) /= L(elbow, elbow);
    L(shoulder_lift, shoulder_lift) -= L(elbow, shoulder_lift) * L(elbow, shoulder_lift);
    L(shoulder_lift, shoulder_pan) -= L(elbow, shoulder_lift) * L(elbow, shoulder_pan);
    L(shoulder_pan, shoulder_pan) -= L(elbow, shoulder_pan) * L(elbow, shoulder_pan);

    // Joint shoulder_lift, index shoulder_lift
    L(shoulder_lift, shoulder_lift) = ScalarTraits::sqrt( L(shoulder_lift, shoulder_lift) );
    L(shoulder_lift, shoulder_pan) /= L(shoulder_lift, shoulder_lift);
    L(shoulder_pan, shoulder_pan) -= L(shoulder_lift, shoulder_pan) * L(shoulder_lift, shoulder_pan);

    // Joint shoulder_pan, index shoulder_pan
    L(shoulder_pan, shoulder_pan) = ScalarTraits::sqrt( L(shoulder_pan, shoulder_pan) );

}

#undef DATA


void ur5::rcg2::JSIM::computeLInverse() {
    //assumes L has been computed already
    Linv(shoulder_pan, shoulder_pan) = 1 / L(shoulder_pan, shoulder_pan);
    Linv(shoulder_lift, shoulder_lift) = 1 / L(shoulder_lift, shoulder_lift);
    Linv(elbow, elbow) = 1 / L(elbow, elbow);
    Linv(wr1, wr1) = 1 / L(wr1, wr1);
    Linv(wr2, wr2) = 1 / L(wr2, wr2);
    Linv(wr3, wr3) = 1 / L(wr3, wr3);
    Linv(shoulder_lift, shoulder_pan) = - Linv(shoulder_pan, shoulder_pan) * (
        ( Linv(shoulder_lift, shoulder_lift) * L(shoulder_lift, shoulder_pan) ) +
            0);
    Linv(elbow, shoulder_lift) = - Linv(shoulder_lift, shoulder_lift) * (
        ( Linv(elbow, elbow) * L(elbow, shoulder_lift) ) +
            0);
    Linv(elbow, shoulder_pan) = - Linv(shoulder_pan, shoulder_pan) * (
        ( Linv(elbow, elbow) * L(elbow, shoulder_pan) ) +
        ( Linv(elbow, shoulder_lift) * L(shoulder_lift, shoulder_pan) ) +
            0);
    Linv(wr1, elbow) = - Linv(elbow, elbow) * (
        ( Linv(wr1, wr1) * L(wr1, elbow) ) +
            0);
    Linv(wr1, shoulder_lift) = - Linv(shoulder_lift, shoulder_lift) * (
        ( Linv(wr1, wr1) * L(wr1, shoulder_lift) ) +
        ( Linv(wr1, elbow) * L(elbow, shoulder_lift) ) +
            0);
    Linv(wr1, shoulder_pan) = - Linv(shoulder_pan, shoulder_pan) * (
        ( Linv(wr1, wr1) * L(wr1, shoulder_pan) ) +
        ( Linv(wr1, elbow) * L(elbow, shoulder_pan) ) +
        ( Linv(wr1, shoulder_lift) * L(shoulder_lift, shoulder_pan) ) +
            0);
    Linv(wr2, wr1) = - Linv(wr1, wr1) * (
        ( Linv(wr2, wr2) * L(wr2, wr1) ) +
            0);
    Linv(wr2, elbow) = - Linv(elbow, elbow) * (
        ( Linv(wr2, wr2) * L(wr2, elbow) ) +
        ( Linv(wr2, wr1) * L(wr1, elbow) ) +
            0);
    Linv(wr2, shoulder_lift) = - Linv(shoulder_lift, shoulder_lift) * (
        ( Linv(wr2, wr2) * L(wr2, shoulder_lift) ) +
        ( Linv(wr2, wr1) * L(wr1, shoulder_lift) ) +
        ( Linv(wr2, elbow) * L(elbow, shoulder_lift) ) +
            0);
    Linv(wr2, shoulder_pan) = - Linv(shoulder_pan, shoulder_pan) * (
        ( Linv(wr2, wr2) * L(wr2, shoulder_pan) ) +
        ( Linv(wr2, wr1) * L(wr1, shoulder_pan) ) +
        ( Linv(wr2, elbow) * L(elbow, shoulder_pan) ) +
        ( Linv(wr2, shoulder_lift) * L(shoulder_lift, shoulder_pan) ) +
            0);
    Linv(wr3, wr2) = - Linv(wr2, wr2) * (
        ( Linv(wr3, wr3) * L(wr3, wr2) ) +
            0);
    Linv(wr3, wr1) = - Linv(wr1, wr1) * (
        ( Linv(wr3, wr3) * L(wr3, wr1) ) +
        ( Linv(wr3, wr2) * L(wr2, wr1) ) +
            0);
    Linv(wr3, elbow) = - Linv(elbow, elbow) * (
        ( Linv(wr3, wr3) * L(wr3, elbow) ) +
        ( Linv(wr3, wr2) * L(wr2, elbow) ) +
        ( Linv(wr3, wr1) * L(wr1, elbow) ) +
            0);
    Linv(wr3, shoulder_lift) = - Linv(shoulder_lift, shoulder_lift) * (
        ( Linv(wr3, wr3) * L(wr3, shoulder_lift) ) +
        ( Linv(wr3, wr2) * L(wr2, shoulder_lift) ) +
        ( Linv(wr3, wr1) * L(wr1, shoulder_lift) ) +
        ( Linv(wr3, elbow) * L(elbow, shoulder_lift) ) +
            0);
    Linv(wr3, shoulder_pan) = - Linv(shoulder_pan, shoulder_pan) * (
        ( Linv(wr3, wr3) * L(wr3, shoulder_pan) ) +
        ( Linv(wr3, wr2) * L(wr2, shoulder_pan) ) +
        ( Linv(wr3, wr1) * L(wr1, shoulder_pan) ) +
        ( Linv(wr3, elbow) * L(elbow, shoulder_pan) ) +
        ( Linv(wr3, shoulder_lift) * L(shoulder_lift, shoulder_pan) ) +
            0);
}


void ur5::rcg2::JSIM::computeInverse()
{
    computeLInverse();

    inverse(0, 0) =
        + ( Linv(0,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(1, 1) =
        + ( Linv(1,shoulder_lift) * Linv(1,shoulder_lift) )
        + ( Linv(1,shoulder_pan) * Linv(1,shoulder_pan) )
        ;
    inverse(1, 0) =
        + ( Linv(1,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(0, 1) = inverse(1, 0);
    inverse(2, 2) =
        + ( Linv(2,elbow) * Linv(2,elbow) )
        + ( Linv(2,shoulder_lift) * Linv(2,shoulder_lift) )
        + ( Linv(2,shoulder_pan) * Linv(2,shoulder_pan) )
        ;
    inverse(2, 1) =
        + ( Linv(2,shoulder_lift) * Linv(1,shoulder_lift) )
        + ( Linv(2,shoulder_pan) * Linv(1,shoulder_pan) )
        ;
    inverse(1, 2) = inverse(2, 1);
    inverse(2, 0) =
        + ( Linv(2,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(0, 2) = inverse(2, 0);
    inverse(3, 3) =
        + ( Linv(3,wr1) * Linv(3,wr1) )
        + ( Linv(3,elbow) * Linv(3,elbow) )
        + ( Linv(3,shoulder_lift) * Linv(3,shoulder_lift) )
        + ( Linv(3,shoulder_pan) * Linv(3,shoulder_pan) )
        ;
    inverse(3, 2) =
        + ( Linv(3,elbow) * Linv(2,elbow) )
        + ( Linv(3,shoulder_lift) * Linv(2,shoulder_lift) )
        + ( Linv(3,shoulder_pan) * Linv(2,shoulder_pan) )
        ;
    inverse(2, 3) = inverse(3, 2);
    inverse(3, 1) =
        + ( Linv(3,shoulder_lift) * Linv(1,shoulder_lift) )
        + ( Linv(3,shoulder_pan) * Linv(1,shoulder_pan) )
        ;
    inverse(1, 3) = inverse(3, 1);
    inverse(3, 0) =
        + ( Linv(3,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(0, 3) = inverse(3, 0);
    inverse(4, 4) =
        + ( Linv(4,wr2) * Linv(4,wr2) )
        + ( Linv(4,wr1) * Linv(4,wr1) )
        + ( Linv(4,elbow) * Linv(4,elbow) )
        + ( Linv(4,shoulder_lift) * Linv(4,shoulder_lift) )
        + ( Linv(4,shoulder_pan) * Linv(4,shoulder_pan) )
        ;
    inverse(4, 3) =
        + ( Linv(4,wr1) * Linv(3,wr1) )
        + ( Linv(4,elbow) * Linv(3,elbow) )
        + ( Linv(4,shoulder_lift) * Linv(3,shoulder_lift) )
        + ( Linv(4,shoulder_pan) * Linv(3,shoulder_pan) )
        ;
    inverse(3, 4) = inverse(4, 3);
    inverse(4, 2) =
        + ( Linv(4,elbow) * Linv(2,elbow) )
        + ( Linv(4,shoulder_lift) * Linv(2,shoulder_lift) )
        + ( Linv(4,shoulder_pan) * Linv(2,shoulder_pan) )
        ;
    inverse(2, 4) = inverse(4, 2);
    inverse(4, 1) =
        + ( Linv(4,shoulder_lift) * Linv(1,shoulder_lift) )
        + ( Linv(4,shoulder_pan) * Linv(1,shoulder_pan) )
        ;
    inverse(1, 4) = inverse(4, 1);
    inverse(4, 0) =
        + ( Linv(4,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(0, 4) = inverse(4, 0);
    inverse(5, 5) =
        + ( Linv(5,wr3) * Linv(5,wr3) )
        + ( Linv(5,wr2) * Linv(5,wr2) )
        + ( Linv(5,wr1) * Linv(5,wr1) )
        + ( Linv(5,elbow) * Linv(5,elbow) )
        + ( Linv(5,shoulder_lift) * Linv(5,shoulder_lift) )
        + ( Linv(5,shoulder_pan) * Linv(5,shoulder_pan) )
        ;
    inverse(5, 4) =
        + ( Linv(5,wr2) * Linv(4,wr2) )
        + ( Linv(5,wr1) * Linv(4,wr1) )
        + ( Linv(5,elbow) * Linv(4,elbow) )
        + ( Linv(5,shoulder_lift) * Linv(4,shoulder_lift) )
        + ( Linv(5,shoulder_pan) * Linv(4,shoulder_pan) )
        ;
    inverse(4, 5) = inverse(5, 4);
    inverse(5, 3) =
        + ( Linv(5,wr1) * Linv(3,wr1) )
        + ( Linv(5,elbow) * Linv(3,elbow) )
        + ( Linv(5,shoulder_lift) * Linv(3,shoulder_lift) )
        + ( Linv(5,shoulder_pan) * Linv(3,shoulder_pan) )
        ;
    inverse(3, 5) = inverse(5, 3);
    inverse(5, 2) =
        + ( Linv(5,elbow) * Linv(2,elbow) )
        + ( Linv(5,shoulder_lift) * Linv(2,shoulder_lift) )
        + ( Linv(5,shoulder_pan) * Linv(2,shoulder_pan) )
        ;
    inverse(2, 5) = inverse(5, 2);
    inverse(5, 1) =
        + ( Linv(5,shoulder_lift) * Linv(1,shoulder_lift) )
        + ( Linv(5,shoulder_pan) * Linv(1,shoulder_pan) )
        ;
    inverse(1, 5) = inverse(5, 1);
    inverse(5, 0) =
        + ( Linv(5,shoulder_pan) * Linv(0,shoulder_pan) )
        ;
    inverse(0, 5) = inverse(5, 0);
}
