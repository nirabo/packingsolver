#include "packingsolver/boxstacks/optimize.hpp"
#include "packingsolver/boxstacks/post_process.hpp"
#include "packingsolver/boxstacks/instance_builder.hpp"
#include "core/cli.hpp"

#include <boost/program_options.hpp>

using namespace packingsolver;
using namespace packingsolver::boxstacks;
namespace po = boost::program_options;

namespace
{

struct BoxstacksCli
{
    using Instance = boxstacks::Instance;
    using Solution = boxstacks::Solution;
    using Output = boxstacks::Output;
    using OptimizeParameters = boxstacks::OptimizeParameters;
    using InstanceBuilder = boxstacks::InstanceBuilder;
    using ParametersHook = core::cli::BoxStacksHook;
    using InputHook = core::cli::BoxStacksInputHook;
    using UsesCsvInput = std::true_type;

    static std::string invalid_path_error(
            const std::string& main_signature)
    {
        return main_signature;
    }

    static void register_options(po::options_description& desc)
    {
        desc.add_options()
            (",h", "Produce help message")
            ;

        core::cli::add_csv_input_options(
                desc,
                true,
                "Input path (JSON format; alternative to --items/--bins/--defects/--parameters)");

        core::cli::add_builder_flag_options(
                desc,
                true,
                false);

        desc.add_options()
            ("objective,f", po::value<Objective>(), "Objective")
            ("leftover-mode,", po::value<boxstacks::LeftoverMode>(), "Leftover mode (bin-packing-with-leftovers): X, Y, XY, XYCut, Staircase")
            ("leftover-value-type,", po::value<LeftoverValueType>(), "Leftover value type (bin-packing-with-leftovers): area, depth")
            ("leftover-all-bins", po::value<bool>(), "also compare the leftover values of all the bins")
            ("unloading-constraint,", po::value<rectangle::UnloadingConstraint>(), "")
            ;

        core::cli::add_output_log_options(desc);

        core::cli::add_run_control_options(
                desc,
                "Seed (not used)");

        desc.add_options()
            ("log-to-stderr,w", "Write log in stderr")
            ("memory-limit,", po::value<Megabytes>(), "Memory limit in mebibytes (default: unlimited)")
            ("linear-programming-solver,", po::value<columngenerationsolver::SolverName>(), "set linear programming solver")
            ("optimization-mode,", po::value<OptimizationMode>(), "set optimization mode")
            ("reduce,", po::value<bool>(), "enable/disable instance reduction (preprocessing)")
            ("use-box-bounds,", po::value<bool>(), "enable/disable the box relaxation bound")
            ;

        core::cli::add_sequential_value_correction_options(desc);

        desc.add_options()
            ("anytime-tree-search-initial-queue-size,", po::value<NodeId>(), "")
            ("anytime-sequential-onedimensional-rectangle-rectangle-initial-queue-size,", po::value<NodeId>(), "")
            ("post-process-last-bin-maximum-number-of-items,", po::value<ItemPos>(), "re-optimize the last bin in the post-process only if it contains fewer items")
            ("not-anytime-tree-search-queue-size,", po::value<NodeId>(), "")
            ("not-anytime-sequential-value-correction-subproblem-tree-search-queue-size,", po::value<NodeId>(), "")
            ("not-anytime-sequential-value-correction-subproblem-rectangle-tree-search-queue-size,", po::value<NodeId>(), "")
            ("not-anytime-sequential-onedimensional-rectangle-rectangle-tree-search-queue-size,", po::value<NodeId>(), "")
            ("not-anytime-sequential-value-correction-number-of-iterations,", po::value<Counter>(), "")
            ("group-identical-bins,", po::value<bool>(), "")
            ;
    }

    static void configure_builder(
            InstanceBuilder& instance_builder,
            const po::variables_map& vm)
    {
        if (vm.count("objective"))
            instance_builder.set_objective(vm["objective"].as<Objective>());
        if (vm.count("leftover-mode"))
            instance_builder.set_leftover_mode(vm["leftover-mode"].as<boxstacks::LeftoverMode>());
        if (vm.count("leftover-value-type"))
            instance_builder.set_leftover_value_type(vm["leftover-value-type"].as<LeftoverValueType>());
        if (vm.count("leftover-all-bins"))
            instance_builder.set_leftover_all_bins(vm["leftover-all-bins"].as<bool>());
        if (vm.count("unloading-constraint"))
            instance_builder.set_unloading_constraint(vm["unloading-constraint"].as<rectangle::UnloadingConstraint>());
    }

    static void configure_parameters(
            OptimizeParameters& parameters,
            const po::variables_map& vm)
    {
        if (vm.count("use-box-bounds"))
            parameters.use_box_bounds = vm["use-box-bounds"].as<bool>();
        if (vm.count("anytime-tree-search-initial-queue-size"))
            parameters.anytime_tree_search_initial_queue_size = vm["anytime-tree-search-initial-queue-size"].as<NodeId>();
        if (vm.count("anytime-sequential-onedimensional-rectangle-rectangle-initial-queue-size"))
            parameters.anytime_sequential_onedimensional_rectangle_rectangle_initial_queue_size = vm["anytime-sequential-onedimensional-rectangle-rectangle-initial-queue-size"].as<NodeId>();
        if (vm.count("post-process-last-bin-maximum-number-of-items"))
            parameters.post_process_last_bin_maximum_number_of_items = vm["post-process-last-bin-maximum-number-of-items"].as<ItemPos>();
        if (vm.count("not-anytime-tree-search-queue-size"))
            parameters.not_anytime_tree_search_queue_size = vm["not-anytime-tree-search-queue-size"].as<NodeId>();
        if (vm.count("not-anytime-sequential-value-correction-subproblem-tree-search-queue-size"))
            parameters.not_anytime_sequential_value_correction_subproblem_tree_search_queue_size = vm["not-anytime-sequential-value-correction-subproblem-tree-search-queue-size"].as<NodeId>();
        if (vm.count("not-anytime-sequential-value-correction-subproblem-rectangle-tree-search-queue-size"))
            parameters.not_anytime_sequential_value_correction_subproblem_rectangle_tree_search_queue_size = vm["not-anytime-sequential-value-correction-subproblem-rectangle-tree-search-queue-size"].as<NodeId>();
        if (vm.count("not-anytime-sequential-onedimensional-rectangle-rectangle-tree-search-queue-size"))
            parameters.not_anytime_sequential_onedimensional_rectangle_rectangle_tree_search_queue_size = vm["not-anytime-sequential-onedimensional-rectangle-rectangle-tree-search-queue-size"].as<NodeId>();
    }

    static Output optimize(
            const Instance& instance,
            const OptimizeParameters& parameters)
    {
        return packingsolver::boxstacks::optimize(instance, parameters);
    }

    static Solution post_process(
            Solution solution,
            const po::variables_map& vm)
    {
        if (vm.count("group-identical-bins")) {
            GroupIdenticalBinsOutput gib_output = group_identical_bins(solution);
            solution = gib_output.solution_pool.best();
        }
        return solution;
    }
};

}

int main(int argc, char* argv[])
{
    return core::cli::run_cli<BoxstacksCli>(argc, argv, FUNC_SIGNATURE);
}
