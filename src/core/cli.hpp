#pragma once

#include "packingsolver/algorithms/common.hpp"
#include "columngenerationsolver/commons.hpp"

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>

#include <iostream>
#include <ostream>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace packingsolver
{
namespace core
{
namespace cli
{

/** Register the input options shared by the CSV-based CLIs. */
inline void add_csv_input_options(
        boost::program_options::options_description& desc,
        bool has_defects,
        const char* input_help)
{
    desc.add_options()
        ("input,", boost::program_options::value<std::string>(), input_help)
        ("items,i", boost::program_options::value<std::string>(), "Items path")
        ("bins,b", boost::program_options::value<std::string>(), "Bins path");
    if (has_defects)
        desc.add_options()(
                "defects,d",
                boost::program_options::value<std::string>(),
                "Defects path");
    desc.add_options()(
            "parameters",
            boost::program_options::value<std::string>(),
            "Parameters path");
}

/** Register the builder-flag options shared by the CSV-based CLIs. */
inline void add_builder_flag_options(
        boost::program_options::options_description& desc,
        bool item_profits_auto,
        bool item_multiply_copies)
{
    desc.add_options()
        ("bin-infinite-x", "")
        ("bin-infinite-y", "")
        ("bin-infinite-copies", "")
        ("bin-unweighted", "")
        ("item-infinite-copies", "");
    if (item_profits_auto)
        desc.add_options()("item-profits-auto", "");
    if (item_multiply_copies)
        desc.add_options()(
                "item-multiply-copies",
                boost::program_options::value<ItemPos>(),
                "");
    desc.add_options()
        ("unweighted", "")
        ("no-item-rotation", "");
}

/** Register the output, certificate and log options shared by every CLI. */
inline void add_output_log_options(
        boost::program_options::options_description& desc)
{
    desc.add_options()
        ("output,o", boost::program_options::value<std::string>(), "Output path")
        ("certificate,c", boost::program_options::value<std::string>(), "Certificate path")
        ("log,l", boost::program_options::value<std::string>(), "Log path");
}

/** Register the time/seed/write/verbosity options shared by every CLI. */
inline void add_run_control_options(
        boost::program_options::options_description& desc,
        const char* seed_help)
{
    desc.add_options()
        ("time-limit,t", boost::program_options::value<double>(), "Time limit in seconds")
        ("seed,s", boost::program_options::value<Seed>(), seed_help)
        ("only-write-at-the-end,e", "Only write output and certificate files at the end")
        ("verbosity-level,v", boost::program_options::value<int>(), "Verbosity level");
}

/**
 * Register the sequential-value-correction and first column-generation queue
 * options shared by every CLI.
 */
inline void add_sequential_value_correction_options(
        boost::program_options::options_description& desc)
{
    desc.add_options()
        ("sequential-value-correction-restrict-bin-types,", boost::program_options::value<bool>(), "")
        ("sequential-value-correction-scarce-item-types-profit-factor-exponent,", boost::program_options::value<double>(), "")
        ("sequential-value-correction-initial-profit-relative-space-factor,", boost::program_options::value<double>(), "")
        ("sequential-value-correction-minimum-fill-rate-spread,", boost::program_options::value<double>(), "")
        ("sequential-value-correction-maximum-number-of-iterations-without-improvement,", boost::program_options::value<Counter>(), "")
        ("column-generation-subproblem-tree-search-queue-size,", boost::program_options::value<NodeId>(), "set column generation subproblem queue size");
}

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
                    const Output& output)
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

/** Read the optimization parameter fields shared by all six CLIs. */
template <typename OptimizeParameters>
void read_common_optimize_parameters(
        OptimizeParameters& parameters,
        const boost::program_options::variables_map& vm)
{
    if (vm.count("linear-programming-solver"))
        parameters.linear_programming_solver_name
            = vm["linear-programming-solver"].as<columngenerationsolver::SolverName>();
    if (vm.count("optimization-mode"))
        parameters.optimization_mode
            = vm["optimization-mode"].as<OptimizationMode>();
    if (vm.count("memory-limit"))
        parameters.memory_limit_megabytes
            = vm["memory-limit"].as<Megabytes>();
    if (vm.count("reduce"))
        parameters.reduction_parameters.reduce
            = vm["reduce"].as<bool>();
    if (vm.count("sequential-value-correction-restrict-bin-types"))
        parameters.sequential_value_correction_restrict_bin_types
            = vm["sequential-value-correction-restrict-bin-types"].as<bool>();
    if (vm.count("sequential-value-correction-scarce-item-types-profit-factor-exponent"))
        parameters.sequential_value_correction_scarce_item_types_profit_factor_exponent
            = vm["sequential-value-correction-scarce-item-types-profit-factor-exponent"].as<double>();
    if (vm.count("sequential-value-correction-initial-profit-relative-space-factor"))
        parameters.sequential_value_correction_initial_profit_relative_space_factor
            = vm["sequential-value-correction-initial-profit-relative-space-factor"].as<double>();
    if (vm.count("sequential-value-correction-minimum-fill-rate-spread"))
        parameters.sequential_value_correction_minimum_fill_rate_spread
            = vm["sequential-value-correction-minimum-fill-rate-spread"].as<double>();
    if (vm.count("sequential-value-correction-maximum-number-of-iterations-without-improvement"))
        parameters.sequential_value_correction_maximum_number_of_iterations_without_improvement
            = vm["sequential-value-correction-maximum-number-of-iterations-without-improvement"].as<Counter>();
    if (vm.count("column-generation-subproblem-tree-search-queue-size"))
        parameters.column_generation_subproblem_tree_search_queue_size
            = vm["column-generation-subproblem-tree-search-queue-size"].as<NodeId>();
    if (vm.count("not-anytime-sequential-value-correction-number-of-iterations"))
        parameters.not_anytime_sequential_value_correction_number_of_iterations
            = vm["not-anytime-sequential-value-correction-number-of-iterations"].as<Counter>();
}

template <typename Family>
bool read_cli_instance(
        typename Family::InstanceBuilder& instance_builder,
        const boost::program_options::variables_map& vm,
        std::ostream& os,
        const boost::program_options::options_description& desc,
        const std::string& main_signature,
        std::true_type)
{
    return read_csv_instance(
            instance_builder,
            vm,
            os,
            desc,
            Family::invalid_path_error(main_signature),
            typename Family::InputHook());
}

template <typename Family>
bool read_cli_instance(
        typename Family::InstanceBuilder& instance_builder,
        const boost::program_options::variables_map& vm,
        std::ostream&,
        const boost::program_options::options_description&,
        const std::string&,
        std::false_type)
{
    instance_builder.read(vm["input"].as<std::string>());
    return true;
}

/**
 * Run one family CLI from option parsing through output/certificate writing.
 *
 * 'Family' is the family registration declared next to its main: it owns the
 * option descriptions, builder/parameter hooks, optimize call and solution
 * post-processing hook. This driver owns the shared control flow and exit
 * behavior.
 */
template <typename Family>
int run_cli(int argc, char* argv[], const std::string& main_signature)
{
    try {
        // Parse program options
        boost::program_options::options_description desc("Allowed options");
        Family::register_options(desc);
        boost::program_options::variables_map vm;
        boost::program_options::store(
                boost::program_options::parse_command_line(argc, argv, desc),
                vm);
        if (vm.count("help")) {
            std::cout << desc << std::endl;;
            return 1;
        }
        try {
            boost::program_options::notify(vm);
        } catch (const boost::program_options::required_option&) {
            std::cout << desc << std::endl;;
            return 1;
        }

        typename Family::InstanceBuilder instance_builder;
        if (!read_cli_instance<Family>(
                    instance_builder,
                    vm,
                    std::cout,
                    desc,
                    main_signature,
                    typename Family::UsesCsvInput())) {
            return 1;
        }
        Family::configure_builder(instance_builder, vm);
        typename Family::Instance instance = instance_builder.build();

        typename Family::OptimizeParameters parameters;
        read_parameters<
            typename Family::Instance,
            typename Family::Solution,
            typename Family::Output>(
                parameters, vm, typename Family::ParametersHook());
        read_common_optimize_parameters(parameters, vm);
        Family::configure_parameters(parameters, vm);

        const typename Family::Output output = Family::optimize(instance, parameters);
        if (vm.count("output"))
            output.write_json_output(vm["output"].as<std::string>());
        typename Family::Solution solution = output.solution_pool.best();
        solution = Family::post_process(solution, vm);
        if (vm.count("certificate"))
            solution.write(vm["certificate"].as<std::string>());
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}

}  // namespace cli
}  // namespace core
}  // namespace packingsolver
