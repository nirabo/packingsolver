#pragma once

#include <atomic>
#include <memory>

#include "packingsolver/onedimensional/optimize.hpp"

namespace packingsolver
{
namespace onedimensional
{

class AlgorithmFormatter
{

public:

    /** Constructor. */
    AlgorithmFormatter(
            const Instance& instance,
            const packingsolver::Parameters<Instance, Solution, Output>& parameters,
            Output& output);

    /** Destructor. */
    ~AlgorithmFormatter();

    /** Print the header. */
    void start();

    /** Print the header. */
    void print_header();

    /** Print current state. */
    void print(
            const std::string& s);

    /** Update the solution. */
    void update_solution(
            const Solution& solution,
            const std::string& s);

    /** Mark the instance as proven infeasible. */
    void update_is_proven_infeasible(
            const std::string& s);

    /** Update the knapsack bound. */
    void update_knapsack_bound(
            Profit profit,
            const std::string& s);

    /** Update the bin packing bound. */
    void update_bin_packing_bound(
            BinPos number_of_bins,
            const std::string& s);

    /**
     * Update the bound on the cutting cost, for the
     * 'VariableSizedBinPackingCuttingCost' objective (see
     * 'Output::cutting_cost_bound').
     */
    void update_cutting_cost_bound(
            Profit cutting_cost,
            const std::string& s);

    /** Update the bin packing bound. */
    void update_variable_sized_bin_packing_bound(
            Profit cost,
            const std::string& s);

    /**
     * Update all applicable bounds from another output, prefixing the
     * labels of its bounds with 's' (see 'prefix_label').
     */
    void update_bounds(
            const Output& output,
            const std::string& s = "");

    /** Method to call at the end of the algorithm. */
    void end();

    /** Get end boolean. */
    std::atomic<bool>& end_boolean();

private:

    struct Impl;
    std::unique_ptr<Impl> impl_;

};

}
}
