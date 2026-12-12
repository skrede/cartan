#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/screw_axis.h>

namespace
{

class int_axes_chain
{
public:
    using scalar_type = double;
    static constexpr int joints = 6;

    int_axes_chain()
        : m_home(cartan::se3<double>::identity())
        , m_axis(cartan::screw_axis<double>::revolute(
              cartan::vector3<double>::UnitZ(), cartan::vector3<double>::Zero()))
    {
    }

    const cartan::se3<double>& home() const { return m_home; }

    int num_joints() const { return joints; }

    const cartan::screw_axis<double>& axis(int) const { return m_axis; }

    int axes() const { return joints; }

    int limits() const { return joints; }

private:
    cartan::se3<double> m_home;
    cartan::screw_axis<double> m_axis;
};

}

int main()
{
    const int_axes_chain chain;
    const Eigen::Vector<double, 6> seed = Eigen::Vector<double, 6>::Zero();
    cartan::basic_ik_runner<cartan::lm<int_axes_chain>> runner;
    runner.setup(chain, chain.home(), seed, cartan::convergence_criteria<double>{});
    return runner.solve().has_value() ? 0 : 1;
}
