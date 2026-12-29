#include "rectangle/benders_decomposition.hpp"

#include "packingsolver/rectangle/algorithm_formatter.hpp"
#include "packingsolver/rectangle/instance_builder.hpp"
#include "packingsolver/rectangle/optimize.hpp"
#include "rectangle/dual_feasible_functions.hpp"
#include "rectangle/bar_relaxation.hpp"
#include "rectangle/item_subset_incompatibility.hpp"
#include "packingsolver/rectangle/solution_builder.hpp"

#include "core/benders_decomposition.hpp"

#include "onedimensional/milp_assignment.hpp"
#include "packingsolver/onedimensional/instance_builder.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>

using namespace packingsolver;
using namespace packingsolver::rectangle;

namespace
{

struct RectangleBendersFamily
{
    using Instance = packingsolver::rectangle::Instance;
    using Solution = packingsolver::rectangle::Solution;
    using SolutionBin = packingsolver::rectangle::SolutionBin;
    using InstanceBuilder = packingsolver::rectangle::InstanceBuilder;
    using OptimizeParameters = packingsolver::rectangle::OptimizeParameters;
    using Parameters = packingsolver::rectangle::BendersDecompositionParameters;
    using BendersOutput = packingsolver::rectangle::BendersDecompositionOutput;
    using AlgorithmFormatter = packingsolver::rectangle::AlgorithmFormatter;
    using MasterInstance = packingsolver::rectangle::Instance;

    /** A selection of up to 3 items is already known compatible (Pass 1b). */
    static constexpr ItemPos known_feasible_below = 3;

    /** Parameters of the 'optimize' call solving a feasibility subproblem. */
    static OptimizeParameters subproblem_parameters(const Parameters& parameters)
    {
        OptimizeParameters sub_parameters;
        sub_parameters.post_process = false;
        sub_parameters.verbosity_level = 0;
        sub_parameters.timer = parameters.timer;
        sub_parameters.optimization_mode
            = (parameters.optimization_mode == OptimizationMode::Exact)?
            OptimizationMode::Exact:
            (parameters.optimization_mode == OptimizationMode::NotAnytimeSequential)?
            OptimizationMode::NotAnytimeSequential:
            OptimizationMode::NotAnytimeDeterministic;
        sub_parameters.not_anytime_tree_search_queue_size = parameters.subproblem_queue_size;
        sub_parameters.linear_programming_solver_name = parameters.linear_programming_solver_name;
        if (parameters.subproblem_use_benders_decomposition_contiguity
                || parameters.subproblem_use_tree_search_packing_classes) {
            sub_parameters.use_tree_search = true;
            sub_parameters.use_benders_decomposition_contiguity
                = parameters.subproblem_use_benders_decomposition_contiguity;
            sub_parameters.use_tree_search_packing_classes
                = parameters.subproblem_use_tree_search_packing_classes;
        }
        return sub_parameters;
    }

    static packingsolver::rectangle::Output optimize(
            const Instance& instance,
            const OptimizeParameters& parameters)
    {
        return packingsolver::rectangle::optimize(instance, parameters);
    }

    static void collect_item_type_counts(
            const SolutionBin& bin,
            std::vector<ItemPos>& counts)
    {
        for (const SolutionItem& item: bin.items)
            counts[item.item_type_id]++;
    }

    static bool supported(const Instance&) { return true; }

    static const MasterInstance& master_instance(
            const Instance& instance,
            std::unique_ptr<MasterInstance>&)
    {
        return instance;
    }

    /** Place a known-compatible 3-item selection directly when possible. */
    static bool append_triplet_placement(
            const Instance& instance,
            BinTypeId bin_type_id,
            const std::vector<std::pair<ItemTypeId, ItemPos>>& selected_items,
            BinPos copies,
            Solution& solution)
    {
        ItemPos total_selected_items = 0;
        for (const std::pair<ItemTypeId, ItemPos>& p: selected_items)
            total_selected_items += p.second;
        if (total_selected_items != 3)
            return false;
        Solution triplet_solution = find_triplet_placement(
                instance, bin_type_id, selected_items);
        if (triplet_solution.number_of_bins() == 0)
            return false;
        solution.append_bin(triplet_solution, 0, copies);
        return true;
    }
};

}

std::vector<double> packingsolver::rectangle::threshold_schedule(ItemPos threshold)
{
    std::vector<double> schedule(threshold, 1.0);
    schedule.push_back(0.0);
    return schedule;
}

ResourceCut packingsolver::rectangle::lift_no_good_cut(
        const ResourceCut& original_cut,
        const Instance& instance,
        BinTypeId bin_type_id,
        const BendersDecompositionParameters& parameters)
{
    struct SEntry
    {
        ItemTypeId item_type_id;
        ItemPos copies;
        double profit;
    };

    std::vector<bool> in_cut(instance.number_of_item_types(), false);
    std::vector<SEntry> s_entries;
    // '|C|' in the paper's own notation: the *original* cover's size, fixed
    // for the whole procedure - every candidate's alpha is measured against
    // this same constant, never against a running total that includes
    // previously lifted coefficients (Algorithm 2 always computes
    // 'alpha_j* := |C| - 1 - z(2D-KP(S, j*))', with '|C| - 1' unchanged
    // throughout the 'for each j*' loop; only 'S' itself grows). Getting
    // this wrong by re-deriving it from a growing running total instead
    // compounds: a larger total inflates the next alpha, which inflates
    // the total further, without bound.
    const double cover_size = original_cut.capacity + 1.0;
    for (const std::pair<ItemTypeId, std::vector<double>>& entry: original_cut.consumption) {
        ItemPos threshold = (ItemPos)entry.second.size() - 1;
        s_entries.push_back({entry.first, threshold, 1.0});
        in_cut[entry.first] = true;
    }

    ResourceCut lifted_cut = original_cut;
    for (ItemTypeId candidate_id = 0;
            candidate_id < instance.number_of_item_types();
            ++candidate_id) {
        if (in_cut[candidate_id])
            continue;
        if (!instance.item_type_fits_bin_type(candidate_id, bin_type_id))
            continue;
        if (parameters.timer.needs_to_end())
            break;

        InstanceBuilder sub_instance_builder;
        sub_instance_builder.set_objective(Objective::Knapsack);
        sub_instance_builder.set_parameters(instance.parameters());
        sub_instance_builder.set_original_instance(instance);
        BinTypeId sub_bin_type_id = sub_instance_builder.add_bin_type_from_original_instance(bin_type_id);
        sub_instance_builder.set_bin_type_copies(sub_bin_type_id, 1);
        sub_instance_builder.set_bin_type_copies_min(sub_bin_type_id, 0);
        for (const SEntry& s_entry: s_entries) {
            ItemTypeId sub_item_type_id = sub_instance_builder.add_item_type_from_original_instance(s_entry.item_type_id);
            sub_instance_builder.set_item_type_profit(sub_item_type_id, s_entry.profit);
            sub_instance_builder.set_item_type_copies(sub_item_type_id, s_entry.copies);
        }
        // j* forced into exactly 1 copy via 'copies_min', at profit 0 (see
        // the function-level comment above for why a profit incentive
        // cannot substitute for this).
        ItemTypeId sub_candidate_id = sub_instance_builder.add_item_type_from_original_instance(candidate_id);
        sub_instance_builder.set_item_type_profit(sub_candidate_id, 0.0);
        sub_instance_builder.set_item_type_copies(sub_candidate_id, 1);
        sub_instance_builder.set_item_type_copies_min(sub_candidate_id, 1);
        Instance sub_instance = sub_instance_builder.build();

        BarRelaxationParameters bar_relaxation_parameters;
        bar_relaxation_parameters.verbosity_level = 0;
        bar_relaxation_parameters.timer = parameters.timer;
        bar_relaxation_parameters.linear_programming_solver_name = parameters.linear_programming_solver_name;
        bar_relaxation_parameters.optimization_mode
            = (parameters.optimization_mode == OptimizationMode::NotAnytimeSequential)?
            OptimizationMode::NotAnytimeSequential:
            OptimizationMode::NotAnytime;
        BarRelaxationOutput bar_relaxation_output = bar_relaxation(sub_instance, bar_relaxation_parameters);

        // j* contributes 0 to the objective by construction, so the
        // reported bound is exactly 'S''s contribution alongside it -
        // no arithmetic needed to back a forced profit back out.
        double s_contribution = bar_relaxation_output.knapsack_bound;
        double alpha = cover_size - 1.0 - s_contribution;
        // '+ 1e-6' guards against floating-point noise from the LP solve
        // rounding an exact integer value down (e.g. 3 computed as
        // 2.9999999997): never enough to round a genuinely fractional
        // value up to the next integer, which would overstate alpha and
        // make the cut unsound.
        ItemPos alpha_rounded = (alpha > 0.0)?
            (ItemPos)std::floor(alpha + 1e-6) : 0;

        if (alpha_rounded > 0) {
            // The presence of j* in the bin is worth 'alpha_rounded': its
            // first copy consumes all of it, its other copies nothing.
            lifted_cut.consumption.push_back(
                    {candidate_id, {(double)alpha_rounded, 0.0}});
            s_entries.push_back({candidate_id, 1, (double)alpha_rounded});
        }
    }
    return lifted_cut;
}

BendersDecompositionOutput packingsolver::rectangle::benders_decomposition(
        const Instance& instance,
        const BendersDecompositionParameters& parameters)
{
    return core::benders::benders_decomposition<RectangleBendersFamily>(
            instance, parameters);
}
