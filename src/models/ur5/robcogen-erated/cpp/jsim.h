#ifndef RCG2_UR5_JSIM_H
#define RCG2_UR5_JSIM_H

#include <iit/rbd/rbd.h>
#include <iit/rbd/StateDependentMatrix.h>

#include "declarations.h"
#include "rbd_types.h"
#include "inertia_properties.h"
#include "transforms.h"

namespace ur5 {
namespace rcg2 {

/**
 * The type of the Joint Space Inertia Matrix (JSIM) of the robot ur5.
 */

struct JSIM : public iit::rbd::StateDependentMatrix<JointState, 6, 6, JSIM >
{
    using JState_t = JointState;
    using Base = iit::rbd::StateDependentMatrix<JointState, 6, 6, JSIM >;
    using Index  = typename Base::Index;
    using Matrix_t = typename Base::MatrixType ;


    JSIM(const InertiaProperties&, Transforms&);
    ~JSIM() {}

    const JSIM& update(const JState_t&);

    /**
     * Computes the matrix L of the L^T L factorization of this JSIM.
     */
    void computeL();

    /**
     * Computes the inverse of the matrix L.
     * Assumes computeL() was called before.
     */
    void computeLInverse();

    /**
     * Computes and stores the inverse of this JSIM.
     * This function does call computeLInverse() first.
     * The algorithm takes advantage of the branch
     * induced sparsity of the robot, if any.
     */
    void computeInverse();

    /**
     * Returns an unmodifiable reference to the matrix L.
     * See also computeL()
     */
    const Matrix_t& getL() const { return L; }

    /**
     * Returns an unmodifiable reference to the inverse of L.
     * See also computeLInverse()
     */
    const Matrix_t& getLInverse() const { return Linv; }

    /**
     * Returns an unmodifiable reference to the last computed inverse of this JSIM
     */
    const Matrix_t& getInverse() const { return inverse; }


    /**
     * Computes L^{-T} times x using only L, exploiting sparsity.
     * Assumes L is already updated.
     */
    template<typename Derived>
    void LinvT_times_x(const iit::rbd::MatrixBase<Derived>& x_cnt);
    /**
     * Computes L^{-1} times x using only L, exploiting sparsity.
     * Assumes L is already updated.
     */
    template<typename Derived>
    void Linv_times_x(const iit::rbd::MatrixBase<Derived>& x_cnt);


    const InertiaProperties& ip;
    Transforms& xt;

    // The composite-inertia tensor for each link
    InertiaMatrix Ic_shoulder;
    InertiaMatrix Ic_upper_arm;
    InertiaMatrix Ic_forearm;
    InertiaMatrix Ic_wrist_1;
    InertiaMatrix Ic_wrist_2;
    const InertiaMatrix& Ic_wrist_3;
    InertiaMatrix Ic_spare;

    Matrix_t L;
    Matrix_t Linv;
    Matrix_t inverse;
};


template<typename Derived>
void JSIM::LinvT_times_x(const iit::rbd::MatrixBase<Derived>& x_cnt)
{
    auto& x = const_cast<iit::rbd::MatrixBase<Derived>& >(x_cnt);
    //assumes L has been computed already
    x(wr3) /= L(wr3, wr3);
    x(wr2) -= L(wr3, wr2) * x(wr3);
    x(wr1) -= L(wr3, wr1) * x(wr3);
    x(elbow) -= L(wr3, elbow) * x(wr3);
    x(shoulder_lift) -= L(wr3, shoulder_lift) * x(wr3);
    x(shoulder_pan) -= L(wr3, shoulder_pan) * x(wr3);
    x(wr2) /= L(wr2, wr2);
    x(wr1) -= L(wr2, wr1) * x(wr2);
    x(elbow) -= L(wr2, elbow) * x(wr2);
    x(shoulder_lift) -= L(wr2, shoulder_lift) * x(wr2);
    x(shoulder_pan) -= L(wr2, shoulder_pan) * x(wr2);
    x(wr1) /= L(wr1, wr1);
    x(elbow) -= L(wr1, elbow) * x(wr1);
    x(shoulder_lift) -= L(wr1, shoulder_lift) * x(wr1);
    x(shoulder_pan) -= L(wr1, shoulder_pan) * x(wr1);
    x(elbow) /= L(elbow, elbow);
    x(shoulder_lift) -= L(elbow, shoulder_lift) * x(elbow);
    x(shoulder_pan) -= L(elbow, shoulder_pan) * x(elbow);
    x(shoulder_lift) /= L(shoulder_lift, shoulder_lift);
    x(shoulder_pan) -= L(shoulder_lift, shoulder_pan) * x(shoulder_lift);
    x(shoulder_pan) /= L(shoulder_pan, shoulder_pan);
}


template<typename Derived>
void JSIM::Linv_times_x(const iit::rbd::MatrixBase<Derived>& x_cnt)
{
    auto& x = const_cast<iit::rbd::MatrixBase<Derived>& >(x_cnt);
    //assumes L has been computed already
    x(shoulder_pan) /= L(shoulder_pan, shoulder_pan);
    x(shoulder_lift) -= L(shoulder_lift, shoulder_pan) * x(shoulder_pan);
    x(shoulder_lift) /= L(shoulder_lift, shoulder_lift);
    x(elbow) -= L(elbow, shoulder_lift) * x(shoulder_lift);
    x(elbow) -= L(elbow, shoulder_pan) * x(shoulder_pan);
    x(elbow) /= L(elbow, elbow);
    x(wr1) -= L(wr1, elbow) * x(elbow);
    x(wr1) -= L(wr1, shoulder_lift) * x(shoulder_lift);
    x(wr1) -= L(wr1, shoulder_pan) * x(shoulder_pan);
    x(wr1) /= L(wr1, wr1);
    x(wr2) -= L(wr2, wr1) * x(wr1);
    x(wr2) -= L(wr2, elbow) * x(elbow);
    x(wr2) -= L(wr2, shoulder_lift) * x(shoulder_lift);
    x(wr2) -= L(wr2, shoulder_pan) * x(shoulder_pan);
    x(wr2) /= L(wr2, wr2);
    x(wr3) -= L(wr3, wr2) * x(wr2);
    x(wr3) -= L(wr3, wr1) * x(wr1);
    x(wr3) -= L(wr3, elbow) * x(elbow);
    x(wr3) -= L(wr3, shoulder_lift) * x(shoulder_lift);
    x(wr3) -= L(wr3, shoulder_pan) * x(shoulder_pan);
    x(wr3) /= L(wr3, wr3);
}


}
}


#endif
