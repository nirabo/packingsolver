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
    BendersDecompositionOutput output(instance);
    AlgorithmFormatter algorithm_formatter(instance, parameters, output);
    algorithm_formatter.start();
    algorithm_formatter.print_header();

    std::vector<core::benders::StaticBinTypeResources> static_resources = core::benders::compute_static_bin_type_resources(instance);
    std::vector<std::pair<ItemTypeId, ItemTypeId>> item_type_precedences = core::benders::compute_item_type_precedences(instance);

    // Cuts accumulated so far, bucketed per bin type.
    std::vector<std::vector<ResourceCut>> dff_cuts_by_bin_type(instance.number_of_bin_types());
    std::vector<std::vector<ResourceCut>> triplet_cuts_by_bin_type(instance.number_of_bin_types());
    std::vector<std::vector<ResourceCut>> chain_cuts_by_bin_type(instance.number_of_bin_types());
    std::vector<std::vector<ResourceCut>> no_good_cuts_by_bin_type(instance.number_of_bin_types());

    // 'true' iff every cut added so far is backed by a proof of
    // infeasibility (a dual-feasible-function or triplet-incompatibility
    // cut always is; a no-good cut only is if
    // its subproblem was proven infeasible, not merely incomplete). The
    // master's relaxation bound is only a valid bound as long as this
    // holds: a cut added without proof
    // may have removed a genuinely feasible (and possibly optimal) region.
    bool all_cuts_proven_infeasible = true;

    // Number of iterations that actually solved at least one feasibility
    // subproblem so far - see
    // 'BendersDecompositionParameters::not_anytime_maximum_number_of_subproblem_solves'.
    Counter number_of_subproblem_solves = 0;

    // Goals of the master problems: the cuts are only ever added, so the
    // bound of a master problem is a bound for the next ones, even if it
    // isn't proven optimal. The best bound of the master problems solved so
    // far is their goal: a solution reaching it is optimal.
    BinPos master_bin_packing_goal = 0;
    Profit master_knapsack_goal = std::numeric_limits<Profit>::infinity();
    Profit master_variable_sized_bin_packing_goal = 0;

    for (output.number_of_iterations = 0;
            ;
            ++output.number_of_iterations) {
        //std::cout << "iteration " << output.number_of_iterations << std::endl;

        // Check maximum number of iterations.
        if (parameters.optimization_mode != OptimizationMode::Anytime
                && parameters.optimization_mode != OptimizationMode::Exact
                && parameters.not_anytime_maximum_number_of_iterations >= 0
                && output.number_of_iterations >= parameters.not_anytime_maximum_number_of_iterations) {
            break;
        }

        // Build and solve the master problem.
        auto master_begin = std::chrono::steady_clock::now();
        onedimensional::Instance master_instance = core::benders::build_master_instance(
                instance,
                static_resources,
                item_type_precedences,
                dff_cuts_by_bin_type,
                triplet_cuts_by_bin_type,
                chain_cuts_by_bin_type,
                no_good_cuts_by_bin_type,
                master_bin_packing_goal,
                master_knapsack_goal,
                master_variable_sized_bin_packing_goal);
        onedimensional::OptimizeParameters master_parameters;
        master_parameters.verbosity_level = 0;
        master_parameters.timer = parameters.timer;
        master_parameters.optimization_mode
            = (parameters.optimization_mode == OptimizationMode::Exact)?
            OptimizationMode::Exact:
            (parameters.optimization_mode == OptimizationMode::NotAnytimeSequential)?
            OptimizationMode::NotAnytimeSequential:
            OptimizationMode::NotAnytimeDeterministic;
        master_parameters.use_tree_search = parameters.master_problem_use_tree_search;
        master_parameters.use_milp_assignment = parameters.master_problem_use_milp_assignment;
        master_parameters.linear_programming_solver_name = parameters.linear_programming_solver_name;
        onedimensional::Output master_output = onedimensional::optimize(
                master_instance, master_parameters);
        auto master_end = std::chrono::steady_clock::now();
        output.master_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                master_end - master_begin).count();

        // Check end.
        if (parameters.timer.needs_to_end())
            break;

        if (all_cuts_proven_infeasible) {
            // 'master_output' is a 'onedimensional::Output', a different
            // type from this 'rectangle::AlgorithmFormatter''s own, so it
            // can't be forwarded via 'update_bounds' - checked manually
            // instead.
            if (master_output.is_proven_infeasible) {
                algorithm_formatter.update_is_proven_infeasible(
                        prefix_label("master", master_output.is_proven_infeasible_label));
            } else if (instance.objective() == Objective::Knapsack) {
                algorithm_formatter.update_knapsack_bound(
                        master_output.knapsack_bound,
                        prefix_label("master", master_output.knapsack_bound_label));
            } else if (instance.objective() == Objective::BinPacking) {
                algorithm_formatter.update_bin_packing_bound(
                        master_output.bin_packing_bound,
                        prefix_label("master", master_output.bin_packing_bound_label));
            } else if (is_variable_sized_bin_packing(instance.objective())) {
                algorithm_formatter.update_variable_sized_bin_packing_bound(
                        master_output.variable_sized_bin_packing_bound,
                        prefix_label("master", master_output.variable_sized_bin_packing_bound_label));
            }
        }
        // Check end.
        if (parameters.timer.needs_to_end())
            break;

        const onedimensional::Solution& master_solution = master_output.solution_pool.best();
        if (instance.objective() == Objective::BinPacking) {
            master_bin_packing_goal = (std::max)(
                    master_bin_packing_goal,
                    master_output.bin_packing_bound);
        } else if (instance.objective() == Objective::Knapsack) {
            master_knapsack_goal = (std::min)(
                    master_knapsack_goal,
                    master_output.knapsack_bound);
        } else if (is_variable_sized_bin_packing(instance.objective())) {
            master_variable_sized_bin_packing_goal = (std::max)(
                    master_variable_sized_bin_packing_goal,
                    master_output.variable_sized_bin_packing_bound);
        }

        // For 'Knapsack', the master's demand constraint is '<=', so the
        // empty selection is always feasible: the master can never itself
        // be infeasible. For 'BinPacking' and 'VariableSizedBinPacking',
        // the demand constraint is an equality (every item must be
        // packed), so a master with too little bin supply genuinely can be
        // infeasible - in which case 'milp_assignment' leaves its solution
        // pool at its default empty entry (0 bins), with no other signal.
        // Since the timer has already been checked above, an empty result
        // here is not a timeout: it means the (sub-)problem given to the
        // master has no feasible solution at all, which should not happen
        // for a well-formed instance.
        if (master_solution.number_of_bins() == 0
                && instance.number_of_items() > 0
                && instance.objective() != Objective::Knapsack) {
            throw std::runtime_error(
                    FUNC_SIGNATURE + ": "
                    "the master problem should not be infeasible.");
        }

        // Stop if this iteration's master candidate cannot possibly beat
        // the current best solution - comparing 'master_solution' itself
        // directly, not 'master_output.bin_packing_bound' (and friends,
        // updated above): the master is solved via an 'Anytime' algorithm,
        // so that separately-tracked bound can lag well behind what the
        // master's own solve actually found, especially once
        // 'master_problem_use_milp_assignment' lets it solve the master to
        // its own proven optimum without that optimum having been
        // propagated into the tracked bound - relying on the bound alone
        // (as 'Output::is_proven_optimal' does) could miss this and keep
        // refining cuts and re-solving subproblems for a candidate already
        // known not to help. Not gated by 'all_cuts_proven_infeasible',
        // unlike the bound updates above: this isn't claiming a proof of
        // optimality, just declining to search further - exactly like the
        // timer/iteration-cap stops elsewhere in this loop, which return the
        // best solution found without asserting it is optimal. An unproven
        // cut already accepted the risk of excluding a genuinely better
        // region for the sake of converging faster; stopping here on that
        // same (possibly unsound) master model is no additional risk.
        if (output.solution_pool.best().feasible()) {
            if (instance.objective() == Objective::Knapsack) {
                if (master_solution.profit() <= output.solution_pool.best().profit())
                    break;
            } else if (instance.objective() == Objective::BinPacking) {
                if (master_solution.number_of_bins() >= output.solution_pool.best().number_of_bins())
                    break;
            } else if (is_variable_sized_bin_packing(instance.objective())) {
                if (master_solution.cost() >= output.solution_pool.best().cost())
                    break;
            }
        }

        // Pass 1: check every bin of the master's candidate for a violated
        // dual-feasible-function inequality before paying for the
        // (potentially expensive) feasibility subproblems. Unlike a
        // no-good cut on an exact selection, a dual-feasible-function cut
        // is a general inequality valid for any selection assigned to a
        // bin of that type, so it is added as a permanent resource. If any
        // bin has one, add the most-violated cut for every bin that has
        // one, and skip the subproblems entirely this iteration.
        bool dff_violation_found = false;
        auto dff_begin = std::chrono::steady_clock::now();
        for (BinPos master_bin_pos = 0;
                master_bin_pos < master_solution.number_of_different_bins();
                ++master_bin_pos) {
            const onedimensional::SolutionBin& master_bin = master_solution.bin(master_bin_pos);
            std::vector<std::pair<ItemTypeId, ItemPos>> selected_items = core::benders::aggregate_bin_items(
                    master_bin, instance.number_of_item_types());
            DualFeasibleFunctionsCut dff_cut = find_most_violated_dual_feasible_function_cut(
                    instance, master_bin.bin_type_id, selected_items);
            if (dff_cut.found) {
                dff_violation_found = true;
                ResourceCut resource_cut;
                resource_cut.capacity = dff_cut.bound;
                for (ItemTypeId item_type_id = 0;
                        item_type_id < instance.number_of_item_types();
                        ++item_type_id) {
                    if (dff_cut.coefficients[item_type_id] != 0.0) {
                        resource_cut.consumption.push_back(
                                {item_type_id, {dff_cut.coefficients[item_type_id]}});
                    }
                }
                dff_cuts_by_bin_type[master_bin.bin_type_id].push_back(resource_cut);
            }
        }
        auto dff_end = std::chrono::steady_clock::now();
        output.dual_feasible_functions_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                dff_end - dff_begin).count();
        if (dff_violation_found) {
            //std::cout << "dff_violation_found" << std::endl;
            output.number_of_dual_feasible_function_terminations++;
            continue;
        }

        // Pass 1b: no bin had a dual-feasible-function violation either;
        // check every bin of the master's candidate for an incompatible
        // triplet (see 'item_subset_incompatibility.hpp') before paying for
        // the (potentially expensive) feasibility subproblems. Like a
        // dual-feasible-function cut, an incompatible triplet is valid
        // for any selection assigned to a bin of that type, so it is
        // added as a permanent resource. If any bin has one, add every
        // one found for every bin that has one, and skip the subproblems
        // entirely this iteration.
        bool triplet_violation_found = false;
        auto triplets_begin = std::chrono::steady_clock::now();
        for (BinPos master_bin_pos = 0;
                master_bin_pos < master_solution.number_of_different_bins();
                ++master_bin_pos) {
            const onedimensional::SolutionBin& master_bin = master_solution.bin(master_bin_pos);
            std::vector<std::pair<ItemTypeId, ItemPos>> selected_items = core::benders::aggregate_bin_items(
                    master_bin, instance.number_of_item_types());
            std::vector<IncompatibleTriplet> incompatible_triplets = find_incompatible_triplets(
                    instance, master_bin.bin_type_id, selected_items);
            for (const IncompatibleTriplet& incompatible_triplet: incompatible_triplets) {
                triplet_violation_found = true;
                // 'item_type_ids' is sorted, so equal ids are already
                // adjacent - group them into a single threshold-schedule
                // entry per distinct item type (see 'ResourceCut''s own
                // doc comment for why a uniform per-unit consumption
                // cannot express this directly).
                ResourceCut resource_cut;
                resource_cut.capacity = 2.0;
                ItemTypeId group_item_type_id = incompatible_triplet.item_type_ids[0];
                ItemPos group_count = 0;
                for (ItemTypeId item_type_id: incompatible_triplet.item_type_ids) {
                    if (item_type_id != group_item_type_id) {
                        resource_cut.consumption.push_back(
                                {group_item_type_id, threshold_schedule(group_count)});
                        group_item_type_id = item_type_id;
                        group_count = 0;
                    }
                    group_count++;
                }
                resource_cut.consumption.push_back(
                        {group_item_type_id, threshold_schedule(group_count)});
                triplet_cuts_by_bin_type[master_bin.bin_type_id].push_back(resource_cut);
            }
        }
        auto triplets_end = std::chrono::steady_clock::now();
        output.triplets_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                triplets_end - triplets_begin).count();
        if (triplet_violation_found) {
            output.number_of_triplet_terminations++;
            continue;
        }

        // Pass 1c: no bin had an incompatible triplet either; check every
        // bin for a violated chain cut (see 'find_violated_chain_cuts').
        // Like the cuts above, it is valid for any selection assigned to a
        // bin of that type, so it is added as a permanent resource.
        bool chain_violation_found = false;
        auto chains_begin = std::chrono::steady_clock::now();
        for (BinPos master_bin_pos = 0;
                master_bin_pos < master_solution.number_of_different_bins();
                ++master_bin_pos) {
            const onedimensional::SolutionBin& master_bin = master_solution.bin(master_bin_pos);
            std::vector<std::pair<ItemTypeId, ItemPos>> selected_items = core::benders::aggregate_bin_items(
                    master_bin, instance.number_of_item_types());
            std::vector<ResourceCut> chain_cuts = core::benders::find_violated_chain_cuts(
                    instance,
                    master_bin.bin_type_id,
                    selected_items,
                    parameters.maximum_number_of_items_in_chain_cuts,
                    parameters.timer);
            for (ResourceCut& chain_cut: chain_cuts) {
                chain_violation_found = true;
                chain_cuts_by_bin_type[master_bin.bin_type_id].push_back(std::move(chain_cut));
            }
        }
        auto chains_end = std::chrono::steady_clock::now();
        output.chains_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                chains_end - chains_begin).count();
        if (chain_violation_found) {
            output.number_of_chain_terminations++;
            continue;
        }

        // Check maximum number of subproblem solves. Checked here, not at
        // the top of the loop alongside
        // 'not_anytime_maximum_number_of_iterations', since only past this
        // point is it known that this iteration will actually solve at
        // least one subproblem below (the 'continue' above skips it
        // otherwise).
        if (parameters.optimization_mode != OptimizationMode::Anytime
                && parameters.optimization_mode != OptimizationMode::Exact
                && parameters.not_anytime_maximum_number_of_subproblem_solves >= 0
                && number_of_subproblem_solves >= parameters.not_anytime_maximum_number_of_subproblem_solves) {
            break;
        }
        number_of_subproblem_solves++;

        // Pass 2: no bin had a dual-feasible-function violation; run the
        // actual geometric feasibility subproblem for every bin, adding one
        // no-good cut per infeasible bin found.
        Solution solution(instance);
        bool all_bins_feasible = true;
        bool need_to_end = false;
        for (BinPos master_bin_pos = 0;
                master_bin_pos < master_solution.number_of_different_bins();
                ++master_bin_pos) {
            const onedimensional::SolutionBin& master_bin = master_solution.bin(master_bin_pos);
            std::vector<std::pair<ItemTypeId, ItemPos>> selected_items = core::benders::aggregate_bin_items(
                    master_bin, instance.number_of_item_types());

            // A bin selecting exactly 3 items is already known
            // geometrically feasible at this point: Pass 1b (above) ran
            // 'find_incompatible_triplets' on this exact selection before
            // this iteration ever reached Pass 2, and did not flag it -
            // only a concrete placement (not just that yes/no answer) is
            // still missing, which 'find_triplet_placement' can supply
            // directly (see its own doc comment), without paying for the
            // general feasibility subproblem below at all. Falls back to
            // it on an (unexpected) empty return instead of trusting the
            // two independent checks agree unconditionally.
            ItemPos total_selected_items = 0;
            for (const std::pair<ItemTypeId, ItemPos>& p: selected_items)
                total_selected_items += p.second;
            if (total_selected_items == 3) {
                Solution triplet_solution = find_triplet_placement(instance, master_bin.bin_type_id, selected_items);
                if (triplet_solution.number_of_bins() > 0) {
                    solution.append_bin(triplet_solution, 0, master_bin.copies);
                    continue;
                }
            }

            // Build subproblem instance.
            InstanceBuilder sub_instance_builder;
            sub_instance_builder.set_objective(Objective::Feasibility);
            sub_instance_builder.set_parameters(instance.parameters());
            sub_instance_builder.set_original_instance(instance);
            BinTypeId sub_bin_type_id = sub_instance_builder.add_bin_type_from_original_instance(master_bin.bin_type_id);
            sub_instance_builder.set_bin_type_copies(sub_bin_type_id, 1);
            sub_instance_builder.set_bin_type_copies_min(sub_bin_type_id, 0);
            std::vector<ItemTypeId> sub_to_orig;
            for (const std::pair<ItemTypeId, ItemPos>& p: selected_items) {
                ItemTypeId sub_item_type_id = sub_instance_builder.add_item_type_from_original_instance(p.first);
                sub_instance_builder.set_item_type_copies(sub_item_type_id, p.second);
                sub_to_orig.push_back(p.first);
            }
            Instance sub_instance = sub_instance_builder.build();

            // Solve.
            OptimizeParameters sub_parameters = RectangleBendersFamily::subproblem_parameters(parameters);
            auto subproblem_begin = std::chrono::steady_clock::now();
            auto sub_output = RectangleBendersFamily::optimize(sub_instance, sub_parameters);
            auto subproblem_end = std::chrono::steady_clock::now();
            output.subproblem_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                    subproblem_end - subproblem_begin).count();
            const Solution& sub_solution = sub_output.solution_pool.best();

            if (sub_solution.number_of_bins() > 0) {
                // 'master_bin.copies' identical physical bins share this
                // exact item selection (that is what 'copies' > 1 on a
                // single master 'SolutionBin' entry means): since the
                // geometric check above only verifies one representative
                // instance (checking it 'master_bin.copies' times would be
                // redundant, they are all identical), every one of them
                // must be reported here, not just the one verified.
                solution.append_bin(
                        sub_solution,
                        0,  // bin_pos
                        master_bin.copies,
                        {master_bin.bin_type_id},
                        sub_to_orig);
            }

            // Check end.
            if (parameters.timer.needs_to_end()) {
                need_to_end = true;
                break;
            }

            if (!sub_solution.feasible()) {
                // Add a no-good cut for every minimal infeasible subset of
                // the selection found (see
                // 'enumerate_minimal_infeasible_subsets') - each one
                // strictly stronger than a single cut built from the whole
                // selection. Added regardless of whether the underlying
                // feasibility subproblem(s) actually *proved* infeasibility
                // or merely ran out of search budget without a definitive
                // answer either way (see 'sub_output.is_proven_infeasible',
                // 'core::benders::SelectionFeasibility::Unknown'): an unproven cut may
                // still speculatively shrink the master's feasible region
                // and help it converge faster, at the cost of the region
                // possibly no longer being a strict superset of the true
                // one - which is exactly what 'core::benders::MinimalInfeasibleSubset::proven'
                // (ANDed into 'all_cuts_proven_infeasible' below) exists to
                // track, so the master's *bound* is never trusted while
                // that risk is live (see the gate on 'all_cuts_proven_infeasible'
                // above, and 'check_cuts_against_best_solution').
                all_bins_feasible = false;
                auto minimal_infeasible_subsets_begin = std::chrono::steady_clock::now();
                std::vector<core::benders::MinimalInfeasibleSubset> minimal_selections
                    = core::benders::enumerate_minimal_infeasible_subsets<RectangleBendersFamily>(
                            instance,
                            master_bin.bin_type_id,
                            selected_items,
                            sub_output.is_proven_infeasible,
                            parameters,
                            parameters.maximum_number_of_no_good_cuts_per_bin);
                auto minimal_infeasible_subsets_end = std::chrono::steady_clock::now();
                output.minimal_infeasible_subsets_time
                    += std::chrono::duration_cast<std::chrono::duration<double>>(
                            minimal_infeasible_subsets_end - minimal_infeasible_subsets_begin).count();
                for (const core::benders::MinimalInfeasibleSubset& minimal_selection: minimal_selections) {
                    ResourceCut resource_cut;
                    ItemPos cut_size = 0;
                    for (const std::pair<ItemTypeId, ItemPos>& p: minimal_selection.items) {
                        cut_size += p.second;
                        resource_cut.consumption.push_back({p.first, threshold_schedule(p.second)});
                    }
                    resource_cut.capacity = (double)cut_size - 1;

                    // Sequentially lifted into a single, stronger cut (see
                    // 'lift_no_good_cut').
                    auto lifting_begin = std::chrono::steady_clock::now();
                    ResourceCut lifted_cut = lift_no_good_cut(
                            resource_cut, instance, master_bin.bin_type_id, parameters);
                    auto lifting_end = std::chrono::steady_clock::now();
                    output.lifting_time += std::chrono::duration_cast<std::chrono::duration<double>>(
                            lifting_end - lifting_begin).count();
                    no_good_cuts_by_bin_type[master_bin.bin_type_id].push_back(std::move(lifted_cut));
                    all_cuts_proven_infeasible
                        = all_cuts_proven_infeasible && minimal_selection.proven;
                }
            }
        }

        // Update solution.
        if (solution.number_of_bins() > 0) {
            std::stringstream ss;
            ss << "BD it " << output.number_of_iterations;
            algorithm_formatter.update_solution(solution, ss.str());
        }

        // Every feasibility subproblem encountered so far (in this
        // iteration and every previous one) has been solved to proven
        // optimality: every cut accumulated so far is therefore sound (see
        // 'check_cuts_against_best_solution'), so none of them should ever
        // exclude the best solution found so far.
        if (all_cuts_proven_infeasible) {
            core::benders::check_cuts_against_best_solution<RectangleBendersFamily>(
                    instance,
                    output.solution_pool.best(),
                    dff_cuts_by_bin_type,
                    triplet_cuts_by_bin_type,
                    chain_cuts_by_bin_type,
                    no_good_cuts_by_bin_type);
        }

        if (need_to_end)
            break;

        if (all_bins_feasible) {
            // Every bin of the master's candidate is geometrically
            // feasible: it is a complete, valid, optimal (given the cuts
            // added so far) solution. Stop.
            break;
        }
        output.number_of_subproblem_terminations++;
    }

    algorithm_formatter.end();
    return output;
}
