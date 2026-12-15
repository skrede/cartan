// A weight handed to a runner whose policy takes none must not compile, since
// the solve would ignore it and return a plausible unweighted answer.
#include "runner_weight_slice.h"

#include "cartan/serial/ik/solver/lm.h"

int main()
{
    using chain_type = cartan::compile_gate::chain_type;
    cartan::basic_ik_runner<cartan::lm<chain_type>> runner;
    return cartan::compile_gate::setup_runner_with_weight(runner);
}
