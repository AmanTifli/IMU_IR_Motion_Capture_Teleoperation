#include <array>
#include <cstddef>
#include <vector>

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

template <typename T> std::vector<std::array<T, 3>> retrieveCombinationsOfThree(const std::vector<T> &items)
{
    std::vector<std::array<T, 3>> result;
    const std::size_t n = items.size();
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n - 2; ++i)
    {
        for (std::size_t j = i + 1; j < n - 1; ++j)
        {
            for (std::size_t k = j + 1; k < n; ++k)
            {
                result.push_back({items[i], items[j], items[k]});
            }
        }
    }
    return result;
}

/**
 * Return every 3-permutation of the input items.
 * Each permutation is stored in a std::array<T,3>.
 *
 * Example:
 *   std::vector<char> v{'A','B','C','D'};
 *   auto perms = permutations_of_three(v);
 *   // perms == {{'A','B','C'}, {'A','C','B'}, {'B','A','C'}, ... , {'D','C','B'}}
 */
template <typename T> std::vector<std::array<T, 3>> retrievePermutationsOfThree(const std::vector<T> &items)
{
    std::vector<std::array<T, 3>> result;
    const std::size_t n = items.size();
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n; ++i)
    {
        for (std::size_t j = 0; j < n; ++j)
        {
            if (j != i)
            {
                for (std::size_t k = 0; k < n; ++k)
                {
                    if (k != i && k != j)
                    {
                        result.push_back({items[i], items[j], items[k]});
                    }
                }
            }
        }
    }
    return result;
}
