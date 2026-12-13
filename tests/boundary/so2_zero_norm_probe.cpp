#include "cartan/lie/se2.h"
#include "cartan/lie/so2.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <cstdlib>
#include <cstring>

// The inputs are parsed from strings chosen at run time so the constructor
// cannot be folded into a constant and the refusal is exercised where it runs.
template <typename Scalar>
static Scalar parse(const char* text)
{
    return static_cast<Scalar>(std::strtod(text, nullptr));
}

template <typename Scalar>
static int construct(const char* cos_text, const char* sin_text)
{
    const cartan::so2<Scalar> rotation(parse<Scalar>(cos_text), parse<Scalar>(sin_text));
    std::printf("cos %f, sin %f\n",
        static_cast<double>(rotation.cos_angle()), static_cast<double>(rotation.sin_angle()));
    return 0;
}

template <typename Scalar>
static int exponentiate_nan()
{
    const Scalar theta = parse<Scalar>("nan");
    const cartan::so2<Scalar> rotation = cartan::so2<Scalar>::exp(theta);
    const cartan::se2<Scalar> pose = cartan::se2<Scalar>::exp(cartan::vector3<Scalar>(theta, Scalar(1), Scalar(0)));
    const bool propagated = std::isnan(rotation.cos_angle()) && std::isnan(pose.rotation().sin_angle());
    std::printf("exp(NaN) propagated: %d\n", propagated ? 1 : 0);
    return propagated ? 0 : 1;
}

template <typename Scalar>
static int run_probe(const std::string& mode)
{
    if (mode == "zero")
    {
        return construct<Scalar>("0", "0");
    }
    if (mode == "infinite")
    {
        return construct<Scalar>("inf", "0");
    }
    if (mode == "exp_nan")
    {
        return exponentiate_nan<Scalar>();
    }
    return construct<Scalar>("3", "4");
}

int main(int argc, char** argv)
{
    const std::string mode = argc > 1 ? argv[1] : "unit";
    const bool single_precision = (argc > 2) && std::strcmp(argv[2], "float") == 0;
    return single_precision ? run_probe<float>(mode) : run_probe<double>(mode);
}
