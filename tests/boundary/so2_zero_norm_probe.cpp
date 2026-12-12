#include "cartan/lie/so2.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

// The components are parsed from a string chosen at run time so the constructor
// cannot be folded into a constant and the refusal is exercised where it runs.
template <typename Scalar>
static int run_probe(bool zero)
{
    const Scalar cos_val = static_cast<Scalar>(std::strtod(zero ? "0" : "3", nullptr));
    const Scalar sin_val = static_cast<Scalar>(std::strtod(zero ? "0" : "4", nullptr));
    const cartan::so2<Scalar> rotation(cos_val, sin_val);
    std::printf("cos %f, sin %f\n",
        static_cast<double>(rotation.cos_angle()), static_cast<double>(rotation.sin_angle()));
    return 0;
}

int main(int argc, char** argv)
{
    const bool zero = (argc > 1) && std::strcmp(argv[1], "zero") == 0;
    const bool single_precision = (argc > 2) && std::strcmp(argv[2], "float") == 0;
    return single_precision ? run_probe<float>(zero) : run_probe<double>(zero);
}
