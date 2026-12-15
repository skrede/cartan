// One policy that takes no weight rejects it for the whole race, even beside a
// policy that would apply it.
#include "runner_weight_slice.h"

#include "cartan/serial/ik/solver/lm.h"
#include "cartan/serial/ik/solver/projected_lm.h"

int main()
{
    using chain_type = cartan::compile_gate::chain_type;
    cartan::basic_ik_runner<cartan::projected_lm<chain_type>, cartan::lm<chain_type>> runner;
    return cartan::compile_gate::setup_runner_with_weight(runner);
}
