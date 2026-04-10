#ifndef RCG2_UR5_TRAITS_H
#define RCG2_UR5_TRAITS_H

#include "declarations.h"
#include "rbd_types.h"
#include "inertia_properties.h"
#include "transforms.h"
#include "forward_dynamics.h"
#include "inverse_dynamics.h"
#include "jsim.h"

namespace ur5 {
namespace rcg2 {


struct Traits
{
    using ScalarTraits = ur5::rcg2::ScalarTraits;
    using JointState = ur5::rcg2::JointState;

    using JointID = ur5::rcg2::JointIDs;
    using LinkID  = ur5::rcg2::LinkIDs;

    static constexpr int joints_count{ur5::rcg2::jointsCount};
    static constexpr int links_count{ur5::rcg2::linksCount};
    static constexpr bool floating_base{false};
    using ExtForces = ur5::rcg2::LinkDataMap<Force>;
    using Transforms =  typename ur5::rcg2::Transforms;

    using InertiaProperties = typename ur5::rcg2::InertiaProperties;
    using InvDynEngine = typename ur5::rcg2::InverseDynamics;
    using JSIM = typename ur5::rcg2::JSIM;
    using FwdDynEngine = typename ur5::rcg2::ForwardDynamics;

    static inline constexpr const JointID* orderedJointIDs() {
        return ur5::rcg2::orderedJointIDs;
    }
    static inline constexpr const LinkID*  orderedLinkIDs() {
        return ur5::rcg2::orderedLinkIDs;
    }
};


}
}

#endif
