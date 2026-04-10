#include <iit/robcogen/test/dynamics_consistency.h>
#include <ur5/rcg2/inertia_properties.h>
#include <ur5/rcg2/transforms.h>
#include <ur5/rcg2/inverse_dynamics.h>
#include <ur5/rcg2/jsim.h>
#include <ur5/rcg2/forward_dynamics.h>
#include <ur5/rcg2/traits.h>

/**
 * This program calls the dynamics-consistency-test implemented in
 * iit::robcogen::test.
 *
 * No arguments are required, all the relevant joint-space quantities are
 * randomly generated.
 *
 * The test prints some output on stdout. All the numerical values should be
 * zero; if that is not the case, there is some inconsistency among the generated
 * dynamics algorithms.
 */
int main(int argc, char** argv)
{
    using namespace ur5::rcg2;
    Transforms xt{};
    InertiaProperties ip;
    InverseDynamics id(ip, xt);
    JSIM jsim(ip, xt);
    ForwardDynamics fd(ip, xt);

    iit::robcogen::test::fixedBaseID< Traits >(id);
    iit::robcogen::test::fixedBaseJSIM< Traits >(id, jsim);
    iit::robcogen::test::fixedBaseFD< Traits >(fd, id);

    return 0;
}
