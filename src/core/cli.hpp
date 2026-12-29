#pragma once

#include "packingsolver/algorithms/common.hpp"

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>

#include <iostream>
#include <ostream>
#include <stdexcept>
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

/** Apply the two unweighted builder flags shared by every CLI. */
template <typename InstanceBuilder>
void apply_unweighted_builder_flags(
        InstanceBuilder& instance_builder,
        const boost::program_options::variables_map& vm)
{
    if (vm.count("unweighted"))
        instance_builder.set_item_types_unweighted();
    if (vm.count("bin-unweighted"))
        instance_builder.set_bin_types_unweighted();
}

/** Read defects when a family supports them. */
template <typename InstanceBuilder>
void read_optional_defects(
        InstanceBuilder& instance_builder,
        const boost::program_options::variables_map& vm,
        const std::string& instance_path)
{
    if (vm.count("defects")) {
        instance_builder.read_defects(vm["defects"].as<std::string>());
    } else if (boost::filesystem::is_regular_file(instance_path + "defects.csv")) {
        instance_builder.read_defects(instance_path + "defects.csv");
    }
}

/** Builder flags for the box and box-stacks CLIs. */
struct BoxInputHook
{
    template <typename InstanceBuilder>
    void operator()(
            InstanceBuilder& instance_builder,
            const boost::program_options::variables_map& vm,
            const std::string&) const
    {
        if (vm.count("bin-infinite-x"))
            instance_builder.set_bin_types_infinite_x();
        if (vm.count("bin-infinite-y"))
            instance_builder.set_bin_types_infinite_y();
        if (vm.count("bin-infinite-copies"))
            instance_builder.set_bin_types_infinite_copies();
        if (vm.count("item-infinite-copies"))
            instance_builder.set_item_types_infinite_copies();
        if (vm.count("no-item-rotation"))
            instance_builder.set_item_types_oriented();
        apply_unweighted_builder_flags(instance_builder, vm);
        if (vm.count("item-profits-auto"))
            instance_builder.set_item_types_profits_auto();
    }
};

/** Box-stacks reads defects and then applies the same flags as box. */
struct BoxStacksInputHook
{
    template <typename InstanceBuilder>
    void operator()(
            InstanceBuilder& instance_builder,
            const boost::program_options::variables_map& vm,
            const std::string& instance_path) const
    {
        read_optional_defects(instance_builder, vm, instance_path);
        BoxInputHook()(instance_builder, vm, instance_path);
    }
};

/** Builder flags for the rectangle and rectangle-guillotine CLIs. */
struct RectangleInputHook
{
    template <typename InstanceBuilder>
    void operator()(
            InstanceBuilder& instance_builder,
            const boost::program_options::variables_map& vm,
            const std::string& instance_path) const
    {
        read_optional_defects(instance_builder, vm, instance_path);
        if (vm.count("item-multiply-copies"))
            instance_builder.multiply_item_types_copies(
                    vm["item-multiply-copies"].as<ItemPos>());
        if (vm.count("bin-infinite-x"))
            instance_builder.set_bin_types_infinite_x();
        if (vm.count("bin-infinite-y"))
            instance_builder.set_bin_types_infinite_y();
        if (vm.count("bin-infinite-copies"))
            instance_builder.set_bin_types_infinite_copies();
        if (vm.count("item-infinite-copies"))
            instance_builder.set_item_types_infinite_copies();
        if (vm.count("no-item-rotation"))
            instance_builder.set_item_types_oriented();
        apply_unweighted_builder_flags(instance_builder, vm);
    }
};

using RectangleguillotineInputHook = RectangleInputHook;

/** Builder flags for the one-dimensional CLI. */
struct OneDimensionalInputHook
{
    template <typename InstanceBuilder>
    void operator()(
            InstanceBuilder& instance_builder,
            const boost::program_options::variables_map& vm,
            const std::string&) const
    {
        if (vm.count("bin-infinite-copies"))
            instance_builder.set_bin_types_infinite_copies();
        if (vm.count("item-infinite-copies"))
            instance_builder.set_item_types_infinite_copies();
        apply_unweighted_builder_flags(instance_builder, vm);
    }
};

/**
 * Read an instance for the CSV-based CLIs.
 *
 * Returns false after printing the missing-input message when neither
 * '--input' nor '--items' is present. The error message for an unresolvable
 * items path is supplied by the caller so FUNC_SIGNATURE keeps naming main.
 */
template <typename InstanceBuilder, typename Hook>
bool read_csv_instance(
        InstanceBuilder& instance_builder,
        const boost::program_options::variables_map& vm,
        std::ostream& os,
        const boost::program_options::options_description& desc,
        const std::string& invalid_path_error,
        Hook hook)
{
    if (vm.count("input")) {
        instance_builder.read(vm["input"].as<std::string>());
        return true;
    }
    if (!vm.count("items")) {
        os << "Missing --input or --items." << std::endl
            << desc << std::endl;
        return false;
    }

    std::string instance_path = vm["items"].as<std::string>();
    if (boost::filesystem::is_regular_file(instance_path)) {
        instance_path = "";
    } else if (boost::filesystem::is_regular_file(instance_path + "_items.csv")) {
        instance_path = instance_path + "_";
    } else if (boost::filesystem::is_regular_file(instance_path + "items.csv")) {
        instance_path = instance_path;
    } else if (boost::filesystem::is_regular_file(instance_path + "/items.csv")) {
        instance_path = instance_path + "/";
    } else {
        throw std::invalid_argument(invalid_path_error);
    }

    if (instance_path.empty()) {
        instance_builder.read_item_types(vm["items"].as<std::string>());
    } else {
        instance_builder.read_item_types(instance_path + "items.csv");
    }

    if (vm.count("bins")) {
        instance_builder.read_bin_types(vm["bins"].as<std::string>());
    } else {
        instance_builder.read_bin_types(instance_path + "bins.csv");
    }

    hook(instance_builder, vm, instance_path);

    if (vm.count("parameters")) {
        instance_builder.read_parameters(vm["parameters"].as<std::string>());
    } else if (boost::filesystem::is_regular_file(instance_path + "parameters.csv")) {
        instance_builder.read_parameters(instance_path + "parameters.csv");
    }
    return true;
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
