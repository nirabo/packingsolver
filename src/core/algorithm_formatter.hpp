#pragma once

#include "packingsolver/algorithms/common.hpp"

#include <atomic>
#include <memory>
#include <mutex>
#include <ostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace packingsolver
{
namespace core
{

/**
 * Shared algorithm formatter engine.
 *
 * The family adapter derives from this class and overrides 'print_header' and
 * 'print' with its objective-specific columns. The common output state, the
 * solution-pool update, the bounds and the lifecycle are defined once here.
 */
template <typename Instance, typename Solution, typename Output, typename Parameters>
class AlgorithmFormatter
{
public:

    using StreamPtr = decltype(std::declval<const Parameters&>().create_os());

    AlgorithmFormatter(
            const Instance& instance,
            const Parameters& parameters,
            Output& output):
        instance_(instance),
        parameters_(parameters),
        output_(output),
        os_(parameters.create_os())
    {
        if (output_.is_proven_optimal())
            end_ = true;
    }

    virtual ~AlgorithmFormatter() = default;

    /** Print the header. */
    virtual void print_header() = 0;

    /** Print current state. */
    virtual void print(
            const std::string& s) = 0;

    /** Print the header. */
    void start()
    {
        if (parameters_.write_json_output)
            output_.json["Parameters"] = parameters_.to_json();

        if (parameters_.verbosity_level == 0)
            return;
        *os_
            << "=================================" << std::endl
            << "          PackingSolver          " << std::endl
            << "=================================" << std::endl
            << std::endl
            << "Problem type" << std::endl
            << "------------" << std::endl
            << Instance::type() << std::endl
            << std::endl
            << "Instance" << std::endl
            << "--------" << std::endl;
        output_.solution_pool.best().instance().format(*os_, parameters_.verbosity_level);
    }

    /** Update the solution. */
    void update_solution(
            const Solution& solution,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        output_.time = parameters_.timer.elapsed_time();
        int new_best = output_.solution_pool.add(solution, s);
        if (new_best == 1) {
            print(s);
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the solution, comparing the leftovers when the profit ties. */
    void update_solution_leftovers(
            const Solution& solution,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        output_.time = parameters_.timer.elapsed_time();
        const Solution& solution_best = output_.solution_pool.best();
        bool updated = false;
        if (solution_best < solution) {
            updated = (output_.solution_pool.add(solution, s) == 1);
        } else if (!(solution < solution_best)
                && solution.leftovers_better(solution_best)) {
            updated = output_.solution_pool.replace_best(solution, s);
        }
        if (updated) {
            print(s);
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Mark the instance as proven infeasible. */
    virtual void update_is_proven_infeasible(
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!output_.is_proven_infeasible) {
            output_.is_proven_infeasible = true;
            output_.is_proven_infeasible_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);
            end_ = true;
        }
    }

    /** Mark the instance as proven infeasible with a specific subset. */
    void update_is_proven_infeasible(
            const std::vector<std::pair<ItemTypeId, ItemPos>>& infeasible_subset,
            const std::string& s)
    {
        ItemPos number_of_items = 0;
        for (const std::pair<ItemTypeId, ItemPos>& p: infeasible_subset)
            number_of_items += p.second;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!output_.is_proven_infeasible
                || number_of_items < output_.infeasible_subset_number_of_items()) {
            output_.is_proven_infeasible = true;
            output_.infeasible_subset = infeasible_subset;
            output_.is_proven_infeasible_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);
            end_ = true;
        }
    }

    /** Update the knapsack bound. */
    void update_knapsack_bound(
            Profit profit,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (profit < output_.knapsack_bound) {
            output_.knapsack_bound = profit;
            output_.knapsack_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the bin packing bound. */
    void update_bin_packing_bound(
            BinPos number_of_bins,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (number_of_bins > output_.bin_packing_bound) {
            output_.bin_packing_bound = number_of_bins;
            output_.bin_packing_bound_label = s;
            // A proven bound above the number of bins actually available means
            // no feasible solution exists. Set before the JSON push/callback/
            // 'is_proven_optimal' check below so they see the complete,
            // up-to-date state in a single update instead of a separate one.
            if (output_.bin_packing_bound > instance_.number_of_bins()) {
                if (!output_.is_proven_infeasible)
                    output_.is_proven_infeasible_label = s;
                output_.is_proven_infeasible = true;
            }
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the cutting cost bound. */
    void update_cutting_cost_bound(
            Profit cutting_cost,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cutting_cost > output_.cutting_cost_bound) {
            output_.cutting_cost_bound = cutting_cost;
            output_.cutting_cost_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the variable-sized bin packing bound. */
    void update_variable_sized_bin_packing_bound(
            Profit cost,
            const std::string& s)
    {
        // For this objective, the algorithms update the bound on the cutting
        // cost (see 'variable_sized_bin_packing_cutting_cost_bound').
        if (instance_.objective() == Objective::VariableSizedBinPackingCuttingCost) {
            throw std::logic_error(
                    FUNC_SIGNATURE + ": "
                    "use 'update_cutting_cost_bound' for the objective "
                    "'VariableSizedBinPackingCuttingCost'.");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (cost > output_.variable_sized_bin_packing_bound) {
            output_.variable_sized_bin_packing_bound = cost;
            output_.variable_sized_bin_packing_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the open-dimension X bound. */
    template <typename T>
    void update_open_dimension_x_bound(
            T x,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (x > output_.open_dimension_x_bound) {
            output_.open_dimension_x_bound = x;
            output_.open_dimension_x_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the open-dimension Y bound. */
    template <typename T>
    void update_open_dimension_y_bound(
            T y,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (y > output_.open_dimension_y_bound) {
            output_.open_dimension_y_bound = y;
            output_.open_dimension_y_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /** Update the open-dimension Z bound. */
    template <typename T>
    void update_open_dimension_z_bound(
            T z,
            const std::string& s)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (z > output_.open_dimension_z_bound) {
            output_.open_dimension_z_bound = z;
            output_.open_dimension_z_bound_label = s;
            if (parameters_.write_json_output)
                output_.json["IntermediaryOutputs"].push_back(output_.to_json());
            parameters_.new_solution_callback(output_);

            if (output_.is_proven_optimal())
                end_ = true;
        }
    }

    /**
     * Update all applicable bounds from another output, prefixing the
     * labels of its bounds with 's' (see 'prefix_label').
     *
     * The common objectives are handled here. A family which reports other
     * bounds overrides 'update_objective_bounds'; a family whose infeasible
     * output carries a subset overrides 'update_infeasible_bound'.
     */
    void update_bounds(
            const Output& output,
            const std::string& s = "")
    {
        if (output.is_proven_infeasible)
            update_infeasible_bound(output, s);
        update_objective_bounds(output, s);
    }

    /** Method to call at the end of the algorithm. */
    void end()
    {
        output_.time = parameters_.timer.elapsed_time();
        if (parameters_.write_json_output)
            output_.json["Output"] = output_.to_json();

        if (parameters_.verbosity_level == 0)
            return;
        *os_
            << std::endl
            << "Final statistics" << std::endl
            << "----------------" << std::endl;
        output_.format(*os_);
        *os_
            << std::endl
            << "Solution" << std::endl
            << "--------" << std::endl;
        output_.solution_pool.best().format(*os_, parameters_.verbosity_level);
    }

    /** Get end boolean. */
    std::atomic<bool>& end_boolean() { return end_; };

    /** Get the output. */
    const Output& output() const { return output_; }

    /** Get the profit of the best solution, which may be updated by other threads. */
    Profit best_solution_profit()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Profit profit = output_.solution_pool.best().profit();
        return profit;
    }

protected:

    /** Update the infeasible marker for a proven-infeasible output. */
    virtual void update_infeasible_bound(
            const Output& output,
            const std::string& s)
    {
        update_is_proven_infeasible(prefix_label(s, output.is_proven_infeasible_label));
    }

    /**
     * Update the objective bounds which the family reports.
     *
     * This covers the objectives shared by every family. A family which
     * reports other bounds extends this method with its own cases.
     */
    virtual void update_objective_bounds(
            const Output& output,
            const std::string& s)
    {
        switch (instance_.objective()) {
        case Objective::Knapsack:
        case Objective::KnapsackWithLeftovers:
            update_knapsack_bound(output.knapsack_bound, prefix_label(s, output.knapsack_bound_label));
            break;
        case Objective::BinPacking:
            update_bin_packing_bound(
                    output.bin_packing_bound,
                    prefix_label(s, output.bin_packing_bound_label));
            break;
        case Objective::VariableSizedBinPacking:
        case Objective::VariableSizedBinPackingWithLeftovers:
            update_variable_sized_bin_packing_bound(
                    output.variable_sized_bin_packing_bound,
                    prefix_label(s, output.variable_sized_bin_packing_bound_label));
            break;
        default:
            break;
        }
    }

    /** Instance. */
    const Instance& instance_;

    /** Parameters. */
    const Parameters& parameters_;

    /** Output. */
    Output& output_;

    /** Output stream. */
    StreamPtr os_;

    /** End boolean. */
    std::atomic<bool> end_{false};

    /** Mutex. */
    std::mutex mutex_;
};

}  // namespace core
}  // namespace packingsolver
