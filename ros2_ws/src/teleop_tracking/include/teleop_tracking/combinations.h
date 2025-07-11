#include <array>
#include <vector>

template <typename T> std::vector<std::array<T, 3>> combinations_of_three(const std::vector<T> &items)
{
    std::vector<std::array<T, 3>> result;
    const std::size_t n = items.size();
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n - 2; ++i)
        for (std::size_t j = i + 1; j < n - 1; ++j)
            for (std::size_t k = j + 1; k < n; ++k)
                result.push_back({items[i], items[j], items[k]});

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
template <typename T> std::vector<std::array<T, 3>> permutations_of_three(const std::vector<T> &items)
{
    std::vector<std::array<T, 3>> result;
    const std::size_t n = items.size();
    if (n < 3)
        return result;

    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j)
            if (j != i)
                for (std::size_t k = 0; k < n; ++k)
                    if (k != i && k != j)
                        result.push_back({items[i], items[j], items[k]});

    return result;
}
