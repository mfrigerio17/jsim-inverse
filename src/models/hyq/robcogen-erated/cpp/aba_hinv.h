#ifndef RCG2_HYQ_ABA_HINV_H
#define RCG2_HYQ_ABA_HINV_H

#include <iit/rbd/rbd.h>
#include <iit/rbd/InertiaMatrix.h>
#include <iit/rbd/robcogen_commons.h>

#include "declarations.h"
#include "inertia_properties.h"
#include "transforms.h"

namespace hyq {
namespace rcg2 {


struct ABA_Hinv
{
public:
    using Hinv_t = Matrix<JointSpaceDimension,JointSpaceDimension>;
    using Finv_t = Matrix<6, JointSpaceDimension>;
    /**
     * Default constructor
     * \param in the inertia properties of the links
     * \param tr the container of all the spatial motion transforms of
     *     the robot HyQ, which will be used by this instance
     *     to compute the dynamics.
     */
    ABA_Hinv(const InertiaProperties&, Transforms&);

    /** Updates all the kinematics transforms used by this instance. */
    void setJointStatus(const JointState& q) {
        xt.update(q);
    }

    void jsim_inverse(const JointState&, Matrix66&, Finv_t&, Hinv_t&);

public:
    const InertiaProperties& ip;
    Transforms& xt;

    mutable Matrix66 IaB;  // support variable

    // support variable for the propagation of articulated inertia
    // set to zero once, here; the zero coefficients are never touched, in the algorithms
    Matrix66 aux_Ia_r = Matrix66::Zero();   // for revolute joint

    // Link 'LF_hipassembly' :
    Matrix66 IA_LF_hipassembly;
    Velocity a_LF_hipassembly;
    Velocity v_LF_hipassembly;
    Velocity c_LF_hipassembly;
    Force    p_LF_hipassembly;
    Force    T_LF_hipassembly;
    // Link 'LF_upperleg' :
    Matrix66 IA_LF_upperleg;
    Velocity a_LF_upperleg;
    Velocity v_LF_upperleg;
    Velocity c_LF_upperleg;
    Force    p_LF_upperleg;
    Force    T_LF_upperleg;
    // Link 'LF_lowerleg' :
    const InertiaMatrix& IA_LF_lowerleg;
    Velocity a_LF_lowerleg;
    Velocity v_LF_lowerleg;
    Velocity c_LF_lowerleg;
    Force    p_LF_lowerleg;
    Force    T_LF_lowerleg;
    // Link 'RF_hipassembly' :
    Matrix66 IA_RF_hipassembly;
    Velocity a_RF_hipassembly;
    Velocity v_RF_hipassembly;
    Velocity c_RF_hipassembly;
    Force    p_RF_hipassembly;
    Force    T_RF_hipassembly;
    // Link 'RF_upperleg' :
    Matrix66 IA_RF_upperleg;
    Velocity a_RF_upperleg;
    Velocity v_RF_upperleg;
    Velocity c_RF_upperleg;
    Force    p_RF_upperleg;
    Force    T_RF_upperleg;
    // Link 'RF_lowerleg' :
    const InertiaMatrix& IA_RF_lowerleg;
    Velocity a_RF_lowerleg;
    Velocity v_RF_lowerleg;
    Velocity c_RF_lowerleg;
    Force    p_RF_lowerleg;
    Force    T_RF_lowerleg;
    // Link 'LH_hipassembly' :
    Matrix66 IA_LH_hipassembly;
    Velocity a_LH_hipassembly;
    Velocity v_LH_hipassembly;
    Velocity c_LH_hipassembly;
    Force    p_LH_hipassembly;
    Force    T_LH_hipassembly;
    // Link 'LH_upperleg' :
    Matrix66 IA_LH_upperleg;
    Velocity a_LH_upperleg;
    Velocity v_LH_upperleg;
    Velocity c_LH_upperleg;
    Force    p_LH_upperleg;
    Force    T_LH_upperleg;
    // Link 'LH_lowerleg' :
    const InertiaMatrix& IA_LH_lowerleg;
    Velocity a_LH_lowerleg;
    Velocity v_LH_lowerleg;
    Velocity c_LH_lowerleg;
    Force    p_LH_lowerleg;
    Force    T_LH_lowerleg;
    // Link 'RH_hipassembly' :
    Matrix66 IA_RH_hipassembly;
    Velocity a_RH_hipassembly;
    Velocity v_RH_hipassembly;
    Velocity c_RH_hipassembly;
    Force    p_RH_hipassembly;
    Force    T_RH_hipassembly;
    // Link 'RH_upperleg' :
    Matrix66 IA_RH_upperleg;
    Velocity a_RH_upperleg;
    Velocity v_RH_upperleg;
    Velocity c_RH_upperleg;
    Force    p_RH_upperleg;
    Force    T_RH_upperleg;
    // Link 'RH_lowerleg' :
    const InertiaMatrix& IA_RH_lowerleg;
    Velocity a_RH_lowerleg;
    Velocity v_RH_lowerleg;
    Velocity c_RH_lowerleg;
    Force    p_RH_lowerleg;
    Force    T_RH_lowerleg;

    // The robot base
    Matrix66 IA_trunk;

    const Scalar& D_LF_hipassembly;
    const Scalar& D_LF_upperleg;
    const Scalar& D_LF_lowerleg;
    const Scalar& D_RF_hipassembly;
    const Scalar& D_RF_upperleg;
    const Scalar& D_RF_lowerleg;
    const Scalar& D_LH_hipassembly;
    const Scalar& D_LH_upperleg;
    const Scalar& D_LH_lowerleg;
    const Scalar& D_RH_hipassembly;
    const Scalar& D_RH_upperleg;
    const Scalar& D_RH_lowerleg;

};

}
}


#endif
