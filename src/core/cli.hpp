#pragma once

#include "packingsolver/algorithms/common.hpp"

#include <boost/program_options.hpp>

#include <string>

namespace packingsolver
{
namespace core
{
namespace cli
{

/**
 * Read the optimization parameters shared by every packing-solver CLI.
 *
 * The family hooks below add only the parameter fields whose options that
 * family registers. The new-solution callback is installed unless
 * 'only-write-at-the-end' is given.
 */
template <typename Instance, typename Solution, typename Output>
void read_common_parameters(
        packingsolver::Parameters<Instance, Solution, Output>& parameters,
        const boost::program_options::variables_map& vm)
{
    parameters.timer.set_sigint_handler();
    parameters.messages_to_stdout = true;
    if (vm.count("time-limit"))
        parameters.timer.set_time_limit(vm["time-limit"].as<double>());
    if (vm.count("verbosity-level"))
        parameters.verbosity_level = vm["verbosity-level"].as<int>();
    if (vm.count("log"))
        parameters.log_path = vm["log"].as<std::string>();
    parameters.log_to_stderr = vm.count("log-to-stderr");
    if (vm.count("column-generation-messages"))
        parameters.column_generation_messages_path
            = vm["column-generation-messages"].as<std::string>();
    if (vm.count("output"))
        parameters.write_json_output = true;
    bool only_write_at_the_end = vm.count("only-write-at-the-end");
    if (!only_write_at_the_end) {

        std::string certificate_path = "";
        if (vm.count("certificate"))
            certificate_path = vm["certificate"].as<std::string>();

        std::string json_output_path = "";
        if (vm.count("output"))
            json_output_path = vm["output"].as<std::string>();

        parameters.new_solution_callback = [
            json_output_path,
            certificate_path](
                    const packingsolver::Output<Instance, Solution>& output)
        {
            if (!json_output_path.empty())
                output.write_json_output(json_output_path);
            if (!certificate_path.empty())
                output.solution_pool.best().write(certificate_path);
        };
    }
}

/** Box-specific parameter fields. */
struct BoxHook
{
    template <typename Parameters>
    void operator()(
            Parameters& parameters,
            const boost::program_options::variables_map& vm) const
    {
        if (vm.count("json-search-tree"))
            parameters.json_search_tree_path
                = vm["json-search-tree"].as<std::string>();
    }
};

/** Box-stacks-specific parameter fields (none beyond the common ones). */
struct BoxStacksHook
{
    template <typename Parameters>
    void operator()(
            Parameters&,
            const boost::program_options::variables_map&) const
    {
    }
};

/** Rectangle-specific parameter fields. */
struct RectangleHook
{
    template <typename Parameters>
    void operator()(
            Parameters& parameters,
            const boost::program_options::variables_map& vm) const
    {
        if (vm.count("dual-pricing-instances-prefix"))
            parameters.dual_pricing_instances_prefix
                = vm["dual-pricing-instances-prefix"].as<std::string>();
        if (vm.count("json-search-tree"))
            parameters.json_search_tree_path
                = vm["json-search-tree"].as<std::string>();
    }
};

/** Rectangle-guillotine-specific parameter fields. */
struct RectangleguillotineHook
{
    template <typename Parameters>
    void operator()(
            Parameters& parameters,
            const boost::program_options::variables_map& vm) const
    {
        if (vm.count("milp-logs-prefix"))
            parameters.milp_logs_prefix
                = vm["milp-logs-prefix"].as<std::string>();
        if (vm.count("dual-pricing-instances-prefix"))
            parameters.dual_pricing_instances_prefix
                = vm["dual-pricing-instances-prefix"].as<std::string>();
        if (vm.count("json-search-tree"))
            parameters.json_search_tree_path
                = vm["json-search-tree"].as<std::string>();
    }
};

/** Irregular-specific parameter fields. */
struct IrregularHook
{
    template <typename Parameters>
    void operator()(
            Parameters& parameters,
            const boost::program_options::variables_map& vm) const
    {
        if (vm.count("milp-logs-prefix"))
            parameters.milp_logs_prefix
                = vm["milp-logs-prefix"].as<std::string>();
        if (vm.count("dual-pricing-instances-prefix"))
            parameters.dual_pricing_instances_prefix
                = vm["dual-pricing-instances-prefix"].as<std::string>();
        if (vm.count("json-search-tree"))
            parameters.json_search_tree_path
                = vm["json-search-tree"].as<std::string>();
    }
};

/** One-dimensional-specific parameter fields. */
struct OneDimensionalHook
{
    template <typename Parameters>
    void operator()(
            Parameters& parameters,
            const boost::program_options::variables_map& vm) const
    {
        if (vm.count("mps-prefix"))
            parameters.mps_prefix = vm["mps-prefix"].as<std::string>();
        if (vm.count("milp-logs-prefix"))
            parameters.milp_logs_prefix
                = vm["milp-logs-prefix"].as<std::string>();
    }
};

/** Read the common parameters and then apply the family hook. */
template <typename Instance, typename Solution, typename Output, typename Hook>
void read_parameters(
        packingsolver::Parameters<Instance, Solution, Output>& parameters,
        const boost::program_options::variables_map& vm,
        Hook hook)
{
    read_common_parameters(parameters, vm);
    hook(parameters, vm);
}

}  // namespace cli
}  // namespace core
}  // namespace packingsolver
