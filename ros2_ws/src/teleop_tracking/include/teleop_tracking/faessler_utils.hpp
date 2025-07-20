#include <array>
#include <cstddef>
#include <vector>

namespace faessler_utils
{
inline size_t calculatePermutations(size_t n, size_t k)
{
    if (k > n)
        return 0;
    size_t result = 1;
    for (size_t i = 0; i < k; ++i)
        result *= (n - i);
    return result;
}

inline size_t calculateCombinations(size_t n, size_t k)
{
    if (k > n)
        return 0;
    /*  Exploit symmetry: nCk == nC(n-k)  */
    if (k > n - k)
        k = n - k;

    size_t result = 1;
    for (size_t i = 1; i <= k; ++i)
        result = result * (n - k + i) / i; // always divides exactly
    return result;
}

inline std::vector<std::array<std::size_t, 3>> retrieveCombinationsOfThreeIndices(std::size_t n)
{
    std::vector<std::array<std::size_t, 3>> result;
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n - 2; ++i)
    {
        for (std::size_t j = i + 1; j < n - 1; ++j)
        {
            for (std::size_t k = j + 1; k < n; ++k)
            {
                result.push_back({i, j, k});
            }
        }
    }
    return result;
}

inline std::vector<std::array<std::size_t, 3>> retrievePermutationsOfThreeIndices(std::size_t n)
{
    std::vector<std::array<std::size_t, 3>> result;
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n; ++i)
    {
        for (std::size_t j = 0; j < n; ++j)
        {
            if (j == i)
                continue;
            for (std::size_t k = 0; k < n; ++k)
            {
                if (k == i || k == j)
                    continue;
                result.push_back({i, j, k});
            }
        }
    }
    return result;
}
} // namespace faessler_utils
