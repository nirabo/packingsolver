#pragma once

#include "packingsolver/algorithms/common.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace packingsolver
{
namespace core
{

/** CCM dual feasible function family 0. */
inline Length f_ccm_0(
        Length capacity,
        Length k,
        Length length)
{
    if (length > capacity - k) {
        return capacity;
    } else if (length < k) {
        return 0;
    } else {
        return length;
    }
}

/** CCM dual feasible function family 1. */
inline Length f_ccm_1(
        Length capacity,
        Length k,
        Length length,
        ItemPos value)
{
    if (length > capacity / 2) {
        // MC(C, S) − MC(C − x, S)
        if (value < 0)
            throw std::invalid_argument(
                    FUNC_SIGNATURE + "; "
                    "capacity: " + std::to_string(capacity) + "; "
                    "k: " + std::to_string(k) + "; "
                    "length: " + std::to_string(length) + "; "
                    "value: " + std::to_string(value) + "; ");
        return value;
    } else if (length < k) {
        return 0;
    } else {
        return 1;
    }
}

/** CCM dual feasible function family 2. */
inline Length f_ccm_2(
        Length capacity,
        Length k,
        Length length)
{
    if (length > capacity / 2) {
        return 2 * (capacity / k - (capacity - length) / k);
    } else if (length == capacity / 2 && capacity % 2 == 0) {
        return capacity / k;
    } else {
        return 2 * (length / k);
    }
}

/**
 * Greedy maximum cardinality: given a pool of piece lengths sorted
 * ascending (with multiplicities), greedily fill 'capacity' and return how
 * many pieces were used. Sorting ascending and greedily filling is optimal
 * for maximizing the count of pieces packed subject to a sum constraint.
 */
inline ItemPos greedy_maximum_cardinality(
        Length capacity,
        const std::vector<std::pair<Length, ItemPos>>& sorted_pool)
{
    Length used = 0;
    ItemPos count = 0;
    for (const auto& p: sorted_pool) {
        Length length = p.first;
        ItemPos copies = p.second;
        if (used + copies * length < capacity) {
            used += copies * length;
            count += copies;
        } else {
            count += (capacity - used) / length;
            break;
        }
    }
    return count;
}

/**
 * 1D relaxation (Dantzig / Dembo-Hammer) profit upper bound: sort items by
 * decreasing profit / volume ratio and greedily fill 'capacity', taking the
 * last item fractionally. Items with a scaled volume of 0 are free (they
 * consume no capacity) and are always fully included.
 *
 * 'volumes[item_type_id]' is the item's scaled volume under some dual
 * feasible function; since that function preserves packing feasibility,
 * this is a valid upper bound on the knapsack objective for any choice of
 * dual feasible function.
 */
template <typename Instance, typename Volume>
Profit dantzig_profit_bound(
        const Instance& instance,
        const std::vector<Volume>& volumes,
        double capacity)
{
    Profit bound = 0.0;
    std::vector<ItemTypeId> sorted_item_type_ids;
    for (ItemTypeId item_type_id = 0;
            item_type_id < instance.number_of_item_types();
            ++item_type_id) {
        // An item that doesn't fit the bin at all can never be packed,
        // regardless of what its (possibly zero, after DFF rounding)
        // scaled volume suggests.
        if (!instance.fits_some_bin(item_type_id))
            continue;
        const auto& item_type = instance.item_type(item_type_id);
        if (volumes[item_type_id] <= 0) {
            bound += item_type.profit * item_type.copies;
        } else {
            sorted_item_type_ids.push_back(item_type_id);
        }
    }
    std::sort(
            sorted_item_type_ids.begin(),
            sorted_item_type_ids.end(),
            [&instance, &volumes](
                ItemTypeId item_type_id_1,
                ItemTypeId item_type_id_2)
            {
                const auto& item_type_1 = instance.item_type(item_type_id_1);
                const auto& item_type_2 = instance.item_type(item_type_id_2);
                return item_type_1.profit * volumes[item_type_id_2]
                    > item_type_2.profit * volumes[item_type_id_1];
            });
    double remaining_capacity = capacity;
    for (ItemTypeId item_type_id: sorted_item_type_ids) {
        if (remaining_capacity <= 0)
            break;
        const auto& item_type = instance.item_type(item_type_id);
        double item_total_volume = (double)volumes[item_type_id] * item_type.copies;
        if (item_total_volume <= remaining_capacity) {
            bound += item_type.profit * item_type.copies;
            remaining_capacity -= item_total_volume;
        } else {
            bound += item_type.profit * (remaining_capacity / volumes[item_type_id]);
            remaining_capacity = 0;
        }
    }
    return bound;
}

}  // namespace core
}  // namespace packingsolver
