#ifndef UR5_GEOMETRY_TRANSFORMS_GEN_H
#define UR5_GEOMETRY_TRANSFORMS_GEN_H

#include "rbd_types.h"
#include "declarations.h"
#include "constants.h"
#include <iit/rbd/compact_transform.h>
#include <iit/rbd/scalar_traits.h>

namespace ur5 {
namespace rcg2 {



using scalar_t = typename ScalarTraits::Scalar;



/**
 * Derived constant expressions
 */
struct Constants
{
};


struct ModelParameters
{
};


struct Parameters
{

    Parameters() {}
    explicit Parameters(const ModelParameters& params) {

    }

    Parameters& operator=(const ModelParameters& params) {

        return *this;
    }
};



using state_t = JointState;

template<typename ACTUAL>
struct Transform : public iit::rbd::TransformBase<scalar_t>,
    public iit::rbd::StateDependentBase<state_t, ACTUAL>
{
    using Base = iit::rbd::TransformBase<scalar_t>;
    Transform() : Base(0) {} // calls explicit constructor setting data to 0
};

using A_XM_B = iit::rbd::A_XM_B< scalar_t >;
using B_XM_A = iit::rbd::B_XM_A< scalar_t >;
using A_XF_B = iit::rbd::A_XF_B< scalar_t >;
using B_XF_A = iit::rbd::B_XF_A< scalar_t >;
using A_XH_B = iit::rbd::A_XH_B< scalar_t >;
using B_XH_A = iit::rbd::B_XH_A< scalar_t >;


struct shoulder_X_base : public Transform<shoulder_X_base>
{
    shoulder_X_base();
    const shoulder_X_base& update(const state_t&);

    A_XM_B shoulder_XM_base() const { return this->template as<A_XM_B>(); }
    B_XM_A base_XM_shoulder() const { return this->template as<B_XM_A>(); }
    A_XF_B shoulder_XF_base() const { return this->template as<A_XF_B>(); }
    B_XF_A base_XF_shoulder() const { return this->template as<B_XF_A>(); }
    A_XH_B shoulder_XH_base() const { return this->template as<A_XH_B>(); }
    B_XH_A base_XH_shoulder() const { return this->template as<B_XH_A>(); }

};


struct upper_arm_X_shoulder : public Transform<upper_arm_X_shoulder>
{
    upper_arm_X_shoulder();
    const upper_arm_X_shoulder& update(const state_t&);

    A_XM_B upper_arm_XM_shoulder() const { return this->template as<A_XM_B>(); }
    B_XM_A shoulder_XM_upper_arm() const { return this->template as<B_XM_A>(); }
    A_XF_B upper_arm_XF_shoulder() const { return this->template as<A_XF_B>(); }
    B_XF_A shoulder_XF_upper_arm() const { return this->template as<B_XF_A>(); }
    A_XH_B upper_arm_XH_shoulder() const { return this->template as<A_XH_B>(); }
    B_XH_A shoulder_XH_upper_arm() const { return this->template as<B_XH_A>(); }

};


struct forearm_X_upper_arm : public Transform<forearm_X_upper_arm>
{
    forearm_X_upper_arm();
    const forearm_X_upper_arm& update(const state_t&);

    A_XM_B forearm_XM_upper_arm() const { return this->template as<A_XM_B>(); }
    B_XM_A upper_arm_XM_forearm() const { return this->template as<B_XM_A>(); }
    A_XF_B forearm_XF_upper_arm() const { return this->template as<A_XF_B>(); }
    B_XF_A upper_arm_XF_forearm() const { return this->template as<B_XF_A>(); }
    A_XH_B forearm_XH_upper_arm() const { return this->template as<A_XH_B>(); }
    B_XH_A upper_arm_XH_forearm() const { return this->template as<B_XH_A>(); }

};


struct wrist_1_X_forearm : public Transform<wrist_1_X_forearm>
{
    wrist_1_X_forearm();
    const wrist_1_X_forearm& update(const state_t&);

    A_XM_B wrist_1_XM_forearm() const { return this->template as<A_XM_B>(); }
    B_XM_A forearm_XM_wrist_1() const { return this->template as<B_XM_A>(); }
    A_XF_B wrist_1_XF_forearm() const { return this->template as<A_XF_B>(); }
    B_XF_A forearm_XF_wrist_1() const { return this->template as<B_XF_A>(); }
    A_XH_B wrist_1_XH_forearm() const { return this->template as<A_XH_B>(); }
    B_XH_A forearm_XH_wrist_1() const { return this->template as<B_XH_A>(); }

};


struct wrist_2_X_wrist_1 : public Transform<wrist_2_X_wrist_1>
{
    wrist_2_X_wrist_1();
    const wrist_2_X_wrist_1& update(const state_t&);

    A_XM_B wrist_2_XM_wrist_1() const { return this->template as<A_XM_B>(); }
    B_XM_A wrist_1_XM_wrist_2() const { return this->template as<B_XM_A>(); }
    A_XF_B wrist_2_XF_wrist_1() const { return this->template as<A_XF_B>(); }
    B_XF_A wrist_1_XF_wrist_2() const { return this->template as<B_XF_A>(); }
    A_XH_B wrist_2_XH_wrist_1() const { return this->template as<A_XH_B>(); }
    B_XH_A wrist_1_XH_wrist_2() const { return this->template as<B_XH_A>(); }

};


struct wrist_3_X_wrist_2 : public Transform<wrist_3_X_wrist_2>
{
    wrist_3_X_wrist_2();
    const wrist_3_X_wrist_2& update(const state_t&);

    A_XM_B wrist_3_XM_wrist_2() const { return this->template as<A_XM_B>(); }
    B_XM_A wrist_2_XM_wrist_3() const { return this->template as<B_XM_A>(); }
    A_XF_B wrist_3_XF_wrist_2() const { return this->template as<A_XF_B>(); }
    B_XF_A wrist_2_XF_wrist_3() const { return this->template as<B_XF_A>(); }
    A_XH_B wrist_3_XH_wrist_2() const { return this->template as<A_XH_B>(); }
    B_XH_A wrist_2_XH_wrist_3() const { return this->template as<B_XH_A>(); }

};



struct Transforms
{
    Transforms();

    void update(const state_t&);

    shoulder_X_base m_shoulder_X_base;
    upper_arm_X_shoulder m_upper_arm_X_shoulder;
    forearm_X_upper_arm m_forearm_X_upper_arm;
    wrist_1_X_forearm m_wrist_1_X_forearm;
    wrist_2_X_wrist_1 m_wrist_2_X_wrist_1;
    wrist_3_X_wrist_2 m_wrist_3_X_wrist_2;

};



}
}


#endif
