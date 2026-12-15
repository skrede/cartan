#include "../support/counting_chain.h"

#include "../boundary/boundary_fixtures.h"

#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/concepts/solve_concept.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/serial/chain/chain_concept.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <cartan/serial/fk/detail/axis_specializations.h>

#include <vector>

namespace
{

template <typename Axes, typename Limits>
struct shaped_chain
{
    using scalar_type = double;
    static constexpr int joints = 6;

    const cartan::se3<double>& home() const;

    int num_joints() const;

    cartan::screw_axis<double> axis(int i) const;

    Axes axes() const;

    Limits limits() const;
};

using axis_vector = std::vector<cartan::screw_axis<double>>;
using limit_vector = std::vector<cartan::joint_limits<double>>;

using well_shaped_chain = shaped_chain<axis_vector, limit_vector>;
using int_axes_chain = shaped_chain<int, int>;
using int_vector_axes_chain = shaped_chain<std::vector<int>, limit_vector>;
using axis_vector_limits_chain = shaped_chain<axis_vector, axis_vector>;

struct no_enforce_limits
{
};

template <typename Chain, typename Scalar, int Joints>
struct statusless_policy
{
    using chain_type = Chain;
    using scalar_type = Scalar;
    using limits_type = cartan::no_limits;
    static constexpr int joints = Joints;
    using position_type = typename cartan::joint_state<Scalar, Joints>::position_type;

    void setup(const Chain& chain, const cartan::se3<Scalar>& target, const position_type& q0,
        const cartan::convergence_criteria<Scalar>& criteria);

    cartan::step_result<Scalar> step(const Chain& chain, int units);

    bool converged() const;

    position_type solution() const;

    Scalar error_norm() const;

    int iterations() const;

    void abort();
};

template <typename Chain, typename Scalar, int Joints>
struct handwritten_policy : statusless_policy<Chain, Scalar, Joints>
{
    cartan::ik_status status() const;
};

using fixed6 = cartan::kinematic_chain<double, 6>;
using dynamic_double = cartan::kinematic_chain<double, cartan::dynamic>;
using dynamic_float = cartan::kinematic_chain<float, cartan::dynamic>;
using tagged6 = cartan::fixtures::six_joint_static_chain<double>;

static_assert(!cartan::chain<int_axes_chain>);
static_assert(!cartan::chain<int_vector_axes_chain>);
static_assert(!cartan::chain<axis_vector_limits_chain>);

static_assert(!cartan::solve_policy<cartan::lm<fixed6, no_enforce_limits>>);
static_assert(!cartan::solve_policy<handwritten_policy<int_axes_chain, double, 6>>);
static_assert(!cartan::solve_policy<handwritten_policy<fixed6, float, 6>>);
static_assert(!cartan::solve_policy<handwritten_policy<fixed6, double, 5>>);
static_assert(!cartan::solve_policy<statusless_policy<fixed6, double, 6>>);

static_assert(cartan::chain<well_shaped_chain>);
static_assert(cartan::chain<fixed6>);
static_assert(cartan::chain<dynamic_double>);
static_assert(cartan::chain<dynamic_float>);
static_assert(cartan::chain<tagged6>);
static_assert(cartan::chain<cartan::kinematic_chain<long double, 6>>);
static_assert(cartan::chain<cartan::detail::generic_chain_wrapper<fixed6>>);
static_assert(cartan::chain<cartan::testing::counting_chain<fixed6>>);
static_assert(cartan::chain<cartan::fixtures::dynamic_chain_adapter<double>>);

static_assert(cartan::solve_policy<handwritten_policy<fixed6, double, 6>>);
static_assert(cartan::solve_policy<cartan::lm<fixed6>>);
static_assert(cartan::solve_policy<cartan::dls<fixed6, cartan::clamp_limits>>);
static_assert(cartan::solve_policy<cartan::newton_raphson<tagged6>>);
static_assert(cartan::solve_policy<cartan::lbfgsb<dynamic_double, cartan::null_space_limits>>);
static_assert(cartan::solve_policy<cartan::projected_lm<fixed6>>);
static_assert(cartan::solve_policy<cartan::restart_wrapper<fixed6, cartan::lm<fixed6>>>);
static_assert(cartan::solve_policy<cartan::lm<cartan::testing::counting_chain<fixed6>>>);
static_assert(cartan::solve_policy<cartan::lm<cartan::fixtures::dynamic_chain_adapter<double>>>);

}

int main()
{
    return 0;
}
