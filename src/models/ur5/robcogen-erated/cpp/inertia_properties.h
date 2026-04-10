#ifndef RCG2_UR5_INERTIA_PROPERTIES_H
#define RCG2_UR5_INERTIA_PROPERTIES_H

#include <iit/rbd/rbd.h>
#include <iit/rbd/InertiaMatrix.h>
#include <iit/rbd/utils.h>

#include "declarations.h"
#include "constants.h"

namespace ur5 {
namespace rcg2 {


/**
 * A container for the runtime parameters of the inertia of the robot.
 *
 * Inertia parameters are non-constant inertia-properties, symbolically
 * defined in the robot model.
 * As the value of the parameters must be resolved at runtime, we refer
 * to them as "runtime parameters", "runtime dynamics parameters",
 * "runtime inertia parameters", etc.
 *
 * Unfortunately, the literature commonly refers to the inertia-properties
 * as "inertia parameters". Do not confuse them. In RobCoGen, the parameters
 * are the non-constant values of the properties.
 */
struct RuntimeInertiaParams
{
    RuntimeInertiaParams() {
        defaults();
    }
    void defaults() {
    }
};


/**
 * A container for the inertial properties of the links of the robot
 */

class InertiaProperties
{
public:
    InertiaProperties();
    ~InertiaProperties() {};

    const InertiaMatrix& getTensor_shoulder() const {
        return tensor_shoulder;
    }
    const InertiaMatrix& getTensor_upper_arm() const {
        return tensor_upper_arm;
    }
    const InertiaMatrix& getTensor_forearm() const {
        return tensor_forearm;
    }
    const InertiaMatrix& getTensor_wrist_1() const {
        return tensor_wrist_1;
    }
    const InertiaMatrix& getTensor_wrist_2() const {
        return tensor_wrist_2;
    }
    const InertiaMatrix& getTensor_wrist_3() const {
        return tensor_wrist_3;
    }
    Scalar getMass_shoulder() const {
        return tensor_shoulder.getMass();
    }
    Scalar getMass_upper_arm() const {
        return tensor_upper_arm.getMass();
    }
    Scalar getMass_forearm() const {
        return tensor_forearm.getMass();
    }
    Scalar getMass_wrist_1() const {
        return tensor_wrist_1.getMass();
    }
    Scalar getMass_wrist_2() const {
        return tensor_wrist_2.getMass();
    }
    Scalar getMass_wrist_3() const {
        return tensor_wrist_3.getMass();
    }
    const Vector3& getCOM_shoulder() const {
        return com_shoulder;
    }
    const Vector3& getCOM_upper_arm() const {
        return com_upper_arm;
    }
    const Vector3& getCOM_forearm() const {
        return com_forearm;
    }
    const Vector3& getCOM_wrist_1() const {
        return com_wrist_1;
    }
    const Vector3& getCOM_wrist_2() const {
        return com_wrist_2;
    }
    const Vector3& getCOM_wrist_3() const {
        return com_wrist_3;
    }
    Scalar getTotalMass() const {
        return
            getMass_shoulder()+
            getMass_upper_arm()+
            getMass_forearm()+
            getMass_wrist_1()+
            getMass_wrist_2()+
            getMass_wrist_3()
        ;
    }


    /*!
     * Set new inertia parameters.
     * A change in the parameters triggers the update of the inertia
     * properties modeled by this instance.
     */
    void updateParameters(const RuntimeInertiaParams&);

private:
    RuntimeInertiaParams parameters;

    InertiaMatrix tensor_shoulder;
    InertiaMatrix tensor_upper_arm;
    InertiaMatrix tensor_forearm;
    InertiaMatrix tensor_wrist_1;
    InertiaMatrix tensor_wrist_2;
    InertiaMatrix tensor_wrist_3;
    Vector3 com_shoulder;
    Vector3 com_upper_arm;
    Vector3 com_forearm;
    Vector3 com_wrist_1;
    Vector3 com_wrist_2;
    Vector3 com_wrist_3;
};

}
}


#endif
