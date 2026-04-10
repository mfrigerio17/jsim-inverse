#ifndef RCG2_UR5_DECLARATIONS_H
#define RCG2_UR5_DECLARATIONS_H

#include <iit/rbd/data_map.h>
#include "rbd_types.h"

namespace ur5 {
namespace rcg2 {

constexpr int JointSpaceDimension{6};
constexpr int jointsCount{6};
/** The total number of rigid bodies that can move */
constexpr int linksCount{6};

typedef Matrix<6, 1> Column6d;
typedef Column6d JointState;

enum JointIDs {
    shoulder_pan, shoulder_lift, elbow, wr1, wr2, wr3
};

enum LinkIDs {
    shoulder, upper_arm, forearm, wrist_1, wrist_2, wrist_3
};

static constexpr const JointIDs orderedJointIDs[jointsCount] = {
    shoulder_pan, shoulder_lift, elbow, wr1, wr2, wr3
};

static constexpr const LinkIDs orderedLinkIDs[linksCount] = {
    shoulder, upper_arm, forearm, wrist_1, wrist_2, wrist_3
};

template<typename T>
using LinkDataMap = iit::rbd::DataMap<T, linksCount, LinkIDs>;

template<typename T>
using JointDataMap = iit::rbd::DataMap<T, jointsCount, JointIDs>;

}
}
#endif
