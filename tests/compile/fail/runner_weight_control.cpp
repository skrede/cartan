// The control for the weighted-runner rejections: the same calls over policies
// that all apply a weight.
#include "runner_weight_slice.h"

#include "cartan/serial/ik/solver/projected_lm.h"
#include "cartan/serial/ik/solver/newton_raphson.h"

int main()
{
    using chain_type = cartan::compile_gate::chain_type;
    cartan::basic_ik_runner<cartan::projected_lm<chain_type>, cartan::newton_raphson<chain_type>> runner;
    cartan::exhaustive_ik_runner<chain_type, cartan::projected_lm<chain_type>> enumeration;
    return cartan::compile_gate::setup_runner_with_weight(runner) + cartan::compile_gate::enumerate_with_weight(enumeration);
}
