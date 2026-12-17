#pragma once

#include <cmath>
#include <limits>

namespace flow_navigation::detail {

// Private arithmetic for a nonnegative numerator (finite or +infinity) and a
// finite positive denominator. Preserve exact equality. Otherwise round the
// quotient upward when its represented product is below the numerator.
template<class Real>
[[nodiscard]] Real positive_quotient_upper(Real numerator, Real denominator) noexcept {
    Real quotient = numerator / denominator;
    if (numerator == Real{0} || !std::isfinite(quotient)) return quotient;
    if (quotient == Real{0}) {
        return std::nextafter(quotient, std::numeric_limits<Real>::infinity());
    }
    int numerator_exponent = 0;
    int denominator_exponent = 0;
    int quotient_exponent = 0;
    const Real numerator_mantissa = std::frexp(numerator, &numerator_exponent);
    const Real denominator_mantissa = std::frexp(denominator, &denominator_exponent);
    const Real quotient_mantissa = std::frexp(quotient, &quotient_exponent);
    // q approximates n/d, so these scaled operands stay near one. Unlike the
    // raw q*d-n residual, the FMA's sign cannot disappear into subnormal zero.
    const Real scaled_numerator = std::ldexp(numerator_mantissa,
        numerator_exponent - quotient_exponent - denominator_exponent);
    if (std::fma(quotient_mantissa, denominator_mantissa, -scaled_numerator) < Real{0}) {
        quotient = std::nextafter(quotient, std::numeric_limits<Real>::infinity());
    }
    return quotient;
}

} // namespace flow_navigation::detail
