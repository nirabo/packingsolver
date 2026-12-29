#include "rectangleguillotine/benders_decomposition.hpp"

#include "packingsolver/rectangleguillotine/algorithm_formatter.hpp"
#include "packingsolver/rectangleguillotine/instance_builder.hpp"
#include "packingsolver/rectangle/instance_builder.hpp"
#include "rectangle/benders_decomposition.hpp"
#include "rectangle/dual_feasible_functions.hpp"
#include "rectangle/item_subset_incompatibility.hpp"

#include "onedimensional/milp_assignment.hpp"
#include "packingsolver/onedimensional/instance_builder.hpp"

#include "core/benders_decomposition.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>

using namespace packingsolver;
using namespace packingsolver::rectangleguillotine;
using packingsolver::rectangle::ResourceCut;
using packingsolver::rectangle::threshold_schedule;

namespace
{

/**
 * Build the non-guillotine relaxation of an instance, on which the master
 * problem and the cuts are built: the same item types and bin types, with
 * the same ids, the bins without their hard trims, and the same resources,
 * which the master problem takes into account. Every guillotine packing of a
 * selection of items in a bin is a packing of this selection in the bin of
 * the relaxation, so the cuts found on it are valid. The other
 * features of the instance (the cut thickness, the soft trims, the defects
 * and the guillotine constraints) only restrict the packings, so they are
 * left to the subproblems.
 */
rectangle::Instance build_relaxation(const Instance& instance)
{
    rectangle::InstanceBuilder relaxation_builder;
    relaxation_builder.set_objective(instance.objective());
    for (BinTypeId bin_type_id = 0;
            bin_type_id < instance.number_of_bin_types();
            ++bin_type_id) {
        const BinType& bin_type = instance.bin_type(bin_type_id);
        Length width = bin_type.rect.w
            - ((bin_type.left_trim_type == TrimType::Hard)? bin_type.left_trim: 0)
            - ((bin_type.right_trim_type == TrimType::Hard)? bin_type.right_trim: 0);
        Length height = bin_type.rect.h
            - ((bin_type.bottom_trim_type == TrimType::Hard)? bin_type.bottom_trim: 0)
            - ((bin_type.top_trim_type == TrimType::Hard)? bin_type.top_trim: 0);
        BinTypeId relaxation_bin_type_id = relaxation_builder.add_bin_type(width, height);
        relaxation_builder.set_bin_type_cost(relaxation_bin_type_id, bin_type.cost);
        relaxation_builder.set_bin_type_copies(relaxation_bin_type_id, bin_type.copies);
        relaxation_builder.set_bin_type_copies_min(relaxation_bin_type_id, bin_type.copies_min);
        for (ResourceId resource_id = 0;
                resource_id < bin_type.number_of_resources();
                ++resource_id) {
            const Resource& resource = bin_type.resource(resource_id);
            ResourceId relaxation_resource_id = relaxation_builder.add_bin_type_resource(
                    relaxation_bin_type_id,
                    resource.capacity,
                    resource.penalize,
                    resource.penalty);
            relaxation_builder.set_bin_type_resource_tolerance(
                    relaxation_bin_type_id,
                    relaxation_resource_id,
                    resource.tolerance);
            for (const std::pair<ItemTypeId, std::vector<double>>& entry: resource.item_consumptions) {
                relaxation_builder.add_resource_consumption(
                        relaxation_bin_type_id,
                        relaxation_resource_id,
                        entry.first,
                        entry.second);
            }
        }
    }
    for (ItemTypeId item_type_id = 0;
            item_type_id < instance.number_of_item_types();
            ++item_type_id) {
        const ItemType& item_type = instance.item_type(item_type_id);
        ItemTypeId relaxation_item_type_id = relaxation_builder.add_item_type(
                item_type.rect.w,
                item_type.rect.h,
                item_type.oriented);
        relaxation_builder.set_item_type_profit(relaxation_item_type_id, item_type.profit);
        relaxation_builder.set_item_type_copies(relaxation_item_type_id, item_type.copies);
        relaxation_builder.set_item_type_copies_min(relaxation_item_type_id, item_type.copies_min);
    }
    return relaxation_builder.build();
}

}

namespace
{

/**
 * Return 'true' iff a penalized resource is supported by the master problem:
 * its capacity is a non-negative integer, and the consumption schedule of
 * each item type is '(1, ..., 1, 0)' (or starts with 0), so that it counts
 * the copies of the item types up to a threshold (see
 * 'add_penalize_resource_constraints' in 'onedimensional/milp_assignment.cpp').
 */
bool penalized_resource_supported(
        const Instance& instance,
        const Resource& resource)
{
    if (resource.capacity < 0.0
            || std::abs(resource.capacity - std::round(resource.capacity)) > 1e-6) {
        return false;
    }
    for (const std::pair<ItemTypeId, std::vector<double>>& entry: resource.item_consumptions) {
        const std::vector<double>& schedule = entry.second;
        if (schedule.empty())
            continue;
        auto consumption = [&schedule](ItemPos copy)
        {
            return (copy < (ItemPos)schedule.size())? schedule[copy]: schedule.back();
        };
        if (consumption(0) == 0.0)
            continue;
        ItemPos copies = instance.item_type(entry.first).copies;
        ItemPos threshold = 0;
        while (threshold <= copies && consumption(threshold) == 1.0)
            ++threshold;
        if (consumption(threshold) != 0.0)
            return false;
    }
    return true;
}

}

bool packingsolver::rectangleguillotine::benders_decomposition_supported(
        const Instance& instance)
{
    if (instance.objective() != Objective::Knapsack
            && instance.objective() != Objective::BinPacking
            && !is_variable_sized_bin_packing(instance.objective())) {
        return false;
    }
    if (instance.number_of_non_empty_stacks() != instance.number_of_item_types())
        return false;
    for (BinTypeId bin_type_id = 0;
            bin_type_id < instance.number_of_bin_types();
            ++bin_type_id) {
        const BinType& bin_type = instance.bin_type(bin_type_id);
        for (ResourceId resource_id = 0;
                resource_id < bin_type.number_of_resources();
                ++resource_id) {
            const Resource& resource = bin_type.resource(resource_id);
            if (resource.penalize && !penalized_resource_supported(instance, resource))
                return false;
        }
    }
    return true;
}

namespace
{

struct GuillotineBendersFamily
{
    using Instance = packingsolver::rectangleguillotine::Instance;
    using Solution = packingsolver::rectangleguillotine::Solution;
    using SolutionBin = packingsolver::rectangleguillotine::SolutionBin;
    using InstanceBuilder = packingsolver::rectangleguillotine::InstanceBuilder;
    using OptimizeParameters = packingsolver::rectangleguillotine::OptimizeParameters;
    using Parameters = packingsolver::rectangleguillotine::BendersDecompositionParameters;
    using BendersOutput = packingsolver::rectangleguillotine::BendersDecompositionOutput;
    using AlgorithmFormatter = packingsolver::rectangleguillotine::AlgorithmFormatter;
    using MasterInstance = packingsolver::rectangle::Instance;

    /** Only an empty selection is skipped; guillotine feasibility checks all. */
    static constexpr ItemPos known_feasible_below = 0;

    /** Parameters of the 'optimize' call solving a feasibility subproblem. */
    static OptimizeParameters subproblem_parameters(const Parameters& parameters)
    {
        OptimizeParameters sub_parameters;
        sub_parameters.verbosity_level = 0;
        sub_parameters.timer = parameters.timer;
        sub_parameters.optimization_mode
            = (parameters.optimization_mode == OptimizationMode::Exact)?
            OptimizationMode::Exact:
            (parameters.optimization_mode == OptimizationMode::NotAnytimeSequential)?
            OptimizationMode::NotAnytimeSequential:
            OptimizationMode::NotAnytimeDeterministic;
        sub_parameters.linear_programming_solver_name = parameters.linear_programming_solver_name;
        return sub_parameters;
    }

    static packingsolver::rectangleguillotine::Output optimize(
            const Instance& instance,
            const OptimizeParameters& parameters)
    {
        return packingsolver::rectangleguillotine::optimize(instance, parameters);
    }

    static void collect_item_type_counts(
            const SolutionBin& bin,
            std::vector<ItemPos>& counts)
    {
        for (const SolutionNode& node: bin.nodes) {
            // The item type of the root node is the bin type.
            if (node.f != -1 && node.item_type_id >= 0)
                counts[node.item_type_id]++;
        }
    }

    static bool supported(const Instance& instance)
    {
        return packingsolver::rectangleguillotine::benders_decomposition_supported(instance);
    }

    static const MasterInstance& master_instance(
            const Instance& instance,
            std::unique_ptr<MasterInstance>& storage)
    {
        storage.reset(new MasterInstance(build_relaxation(instance)));
        return *storage;
    }

    static bool append_triplet_placement(
            const Instance&,
            BinTypeId,
            const std::vector<std::pair<ItemTypeId, ItemPos>>&,
            BinPos,
            Solution&)
    {
        return false;
    }
};

}

const BendersDecompositionOutput packingsolver::rectangleguillotine::benders_decomposition(
        const Instance& instance,
        const BendersDecompositionParameters& parameters)
{
    return core::benders::benders_decomposition<GuillotineBendersFamily>(
            instance, parameters);
}
