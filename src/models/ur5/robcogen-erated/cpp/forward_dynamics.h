#ifndef RCG2_UR5_FORWARD_DYNAMICS_H
#define RCG2_UR5_FORWARD_DYNAMICS_H

#include <iit/rbd/rbd.h>
#include <iit/rbd/InertiaMatrix.h>
#include <iit/rbd/robcogen_commons.h>

#include "declarations.h"
#include "inertia_properties.h"
#include "transforms.h"

namespace ur5 {
namespace rcg2 {

/**
 * The Forward Dynamics solver for the robot ur5.
 *
 * The parameters common to most of the methods are the joint status \c q, the
 * joint velocities \c qd and the joint forces \c tau. The accelerations \c qdd
 * will be filled with the computed values.
 *
 * Overloaded methods without the \c q
 * parameter use the current configuration of the robot; they are provided for
 * the sake of efficiency, in case the kinematics transforms of the robot have
 * already been updated elsewhere with the most recent configuration (eg by a
 * call to setJointStatus()), so that it would be useless to compute them again.
 */

struct ForwardDynamics
{
    using JState_t = JointState;
    using ExtForces = LinkDataMap<Force>;

    /**
     * Default constructor
     * \param ip the inertia properties of the links
     * \param xt the container of all the coordinate transforms of
     *     the robot ur5, which will be used by this instance
     *     to compute the dynamics.
     */
    ForwardDynamics(const InertiaProperties& ip,
                 Transforms& xt);

    /** Updates all the kinematics transforms used by this instance. */
    void setJointStatus(const JointState& q) {
        xt.update(q);
    }

    /** \name Forward dynamics
     * The Articulated-Body-Algorithm to compute the joint accelerations
     */ ///@{
    /**
     * \param[out] qdd the joint accelerations vector
     * \param[in] q the joint position vector
     * \param[in] qd the joint velocity vector
     * \param[in] tau
     * \param fext the external forces, optional. Each force must be
     *              expressed in the reference frame of the link it is
     *              exerted on.
     */
    void fd(
        JState_t& qdd,
        const JState_t& q, const JState_t& qd, const JState_t& tau,
        const ExtForces& fext = zeroExtForces)
    {
        setJointStatus(q);
        fd(qdd, qd, tau, fext);
    }
    void fd(
        JState_t& qdd,
        const JState_t& qd, const JState_t& tau,
        const ExtForces& fext = zeroExtForces);
    ///@}

    //void jsim_inverse(const JointState&, Hinv_t&);

public:
    const InertiaProperties& ip;
    Transforms& xt;

    mutable Matrix66 vcross; // support variables
    mutable Matrix66 IaB;    //

    // support variable for the propagation of articulated inertia
    // set to zero once, here; the zero coefficients are never touched, in the algorithms
    Matrix66 Ia_r{Matrix66::Zero()};   // for revolute joint

    // Link 'shoulder' :
    Matrix66      IA_shoulder;
    Velocity      v_shoulder;
    Acceleration  a_shoulder;
    Velocity      c_shoulder;
    Force         p_shoulder;

    Column6 shoulder_U;
    Scalar shoulder_D;
    Scalar shoulder_u;

    // Link 'upper_arm' :
    Matrix66      IA_upper_arm;
    Velocity      v_upper_arm;
    Acceleration  a_upper_arm;
    Velocity      c_upper_arm;
    Force         p_upper_arm;

    Column6 upper_arm_U;
    Scalar upper_arm_D;
    Scalar upper_arm_u;

    // Link 'forearm' :
    Matrix66      IA_forearm;
    Velocity      v_forearm;
    Acceleration  a_forearm;
    Velocity      c_forearm;
    Force         p_forearm;

    Column6 forearm_U;
    Scalar forearm_D;
    Scalar forearm_u;

    // Link 'wrist_1' :
    Matrix66      IA_wrist_1;
    Velocity      v_wrist_1;
    Acceleration  a_wrist_1;
    Velocity      c_wrist_1;
    Force         p_wrist_1;

    Column6 wrist_1_U;
    Scalar wrist_1_D;
    Scalar wrist_1_u;

    // Link 'wrist_2' :
    Matrix66      IA_wrist_2;
    Velocity      v_wrist_2;
    Acceleration  a_wrist_2;
    Velocity      c_wrist_2;
    Force         p_wrist_2;

    Column6 wrist_2_U;
    Scalar wrist_2_D;
    Scalar wrist_2_u;

    // Link 'wrist_3' :
    const InertiaMatrix& IA_wrist_3;
    Velocity      v_wrist_3;
    Acceleration  a_wrist_3;
    Velocity      c_wrist_3;
    Force         p_wrist_3;

    Column6 wrist_3_U;
    Scalar wrist_3_D;
    Scalar wrist_3_u;



private:
    static const ExtForces zeroExtForces;

};

}
}


#endif
