#ifndef RCG2_UR5_ABA_HINV_H
#define RCG2_UR5_ABA_HINV_H

#include <iit/rbd/rbd.h>
#include <iit/rbd/InertiaMatrix.h>
#include <iit/rbd/robcogen_commons.h>

#include "declarations.h"
#include "inertia_properties.h"
#include "transforms.h"

namespace ur5 {
namespace rcg2 {


struct ABA_Hinv
{
public:
    using Hinv_t = Matrix<JointSpaceDimension,JointSpaceDimension>;
    /**
     * Default constructor
     * \param in the inertia properties of the links
     * \param tr the container of all the spatial motion transforms of
     *     the robot ur5, which will be used by this instance
     *     to compute the dynamics.
     */
    ABA_Hinv(const InertiaProperties&, Transforms&);

    /** Updates all the kinematics transforms used by this instance. */
    void setJointStatus(const JointState& q) {
        xt.update(q);
    }

    void jsim_inverse(const JointState&, Hinv_t&);

public:
    const InertiaProperties& ip;
    Transforms& xt;

    mutable Matrix66 IaB;  // support variable

    // support variable for the propagation of articulated inertia
    // set to zero once, here; the zero coefficients are never touched, in the algorithms
    Matrix66 aux_Ia_r = Matrix66::Zero();   // for revolute joint

    // Link 'shoulder' :
    Matrix66 IA_shoulder;
    Velocity a_shoulder;
    Velocity v_shoulder;
    Velocity c_shoulder;
    Force    p_shoulder;
    Force    T_shoulder;
    // Link 'upper_arm' :
    Matrix66 IA_upper_arm;
    Velocity a_upper_arm;
    Velocity v_upper_arm;
    Velocity c_upper_arm;
    Force    p_upper_arm;
    Force    T_upper_arm;
    // Link 'forearm' :
    Matrix66 IA_forearm;
    Velocity a_forearm;
    Velocity v_forearm;
    Velocity c_forearm;
    Force    p_forearm;
    Force    T_forearm;
    // Link 'wrist_1' :
    Matrix66 IA_wrist_1;
    Velocity a_wrist_1;
    Velocity v_wrist_1;
    Velocity c_wrist_1;
    Force    p_wrist_1;
    Force    T_wrist_1;
    // Link 'wrist_2' :
    Matrix66 IA_wrist_2;
    Velocity a_wrist_2;
    Velocity v_wrist_2;
    Velocity c_wrist_2;
    Force    p_wrist_2;
    Force    T_wrist_2;
    // Link 'wrist_3' :
    const InertiaMatrix& IA_wrist_3;
    Velocity a_wrist_3;
    Velocity v_wrist_3;
    Velocity c_wrist_3;
    Force    p_wrist_3;
    Force    T_wrist_3;


    const Scalar& D_shoulder;
    const Scalar& D_upper_arm;
    const Scalar& D_forearm;
    const Scalar& D_wrist_1;
    const Scalar& D_wrist_2;
    const Scalar& D_wrist_3;

};

}
}


#endif
