// A weight handed to an enumeration whose policy takes none must not compile,
// since every restart would ignore it.
#include "runner_weight_slice.h"

#include "cartan/serial/ik/solver/lm.h"

int main()
{
    using chain_type = cartan::compile_gate::chain_type;
    cartan::exhaustive_ik_runner<chain_type, cartan::lm<chain_type>> enumeration;
    return cartan::compile_gate::enumerate_with_weight(enumeration);
}
