#include "packingsolver/box/optimize.hpp"
#include "packingsolver/box/post_process.hpp"
#include "packingsolver/box/instance_builder.hpp"
#include "core/cli.hpp"

#include <boost/program_options.hpp>

using namespace packingsolver;
using namespace packingsolver::box;
namespace po = boost::program_options;

namespace
{

struct BoxCli
{
    using Instance = box::Instance;
    using Solution = box::Solution;
    using Output = box::Output;
    using OptimizeParameters = box::OptimizeParameters;
    using InstanceBuilder = box::InstanceBuilder;
    using ParametersHook = core::cli::BoxHook;
    using InputHook = core::cli::BoxInputHook;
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
                false,
                "Input path (JSON format; alternative to --items/--bins/--parameters, required for instances using resources)");

        core::cli::add_builder_flag_options(
                desc,
                true,
                false);

        desc.add_options()
            ("objective,f", po::value<Objective>(), "Objective")
            ("leftover-mode,", po::value<box::LeftoverMode>(), "Leftover mode (bin-packing-with-leftovers): X, Y, Z, XY, XZ, YZ, XYZ, XYCut, XZCut, YZCut, XYZCut, Staircase")
            ("leftover-value-type,", po::value<LeftoverValueType>(), "Leftover value type (bin-packing-with-leftovers): area, depth")
            ("leftover-all-bins", po::value<bool>(), "also compare the leftover values of all the bins")
            ("static-stability", po::value<bool>(), "require the solutions to be in static mechanical equilibrium")
            ;

        core::cli::add_output_log_options(desc);

        desc.add_options()
            ("column-generation-messages,", po::value<std::string>(), "Path of the file to write the messages of the column generation to")
            ;

        core::cli::add_run_control_options(
                desc,
                "Seed (not used)");

        desc.add_options()
            ("log-to-stderr,w", "Write log in stderr")
            ("json-search-tree", po::value<std::string>(), "JSON search tree path")
            ("memory-limit,", po::value<Megabytes>(), "Memory limit in mebibytes (default: unlimited)")
            ("reduce,", po::value<bool>(), "enable/disable instance reduction (preprocessing)")
            ("linear-programming-solver,", po::value<columngenerationsolver::SolverName>(), "set linear programming solver")
            ("optimization-mode,", po::value<OptimizationMode>(), "set optimization mode")
            ("use-dual-feasible-functions,", po::value<bool>(), "force running the dual feasible functions bound/infeasibility check even if the instance has more items than the default criterion allows")
            ("use-tree-search,", po::value<bool>(), "enable tree search algorithm")
            ("use-tree-search-maximal-spaces,", po::value<bool>(), "enable tree search with maximal spaces")
            ("use-sequential-value-correction,", po::value<bool>(), "enable sequential-value-correction")
            ("use-column-generation,", po::value<bool>(), "enable column-generation")
            ("use-dichotomic-search,", po::value<bool>(), "enable dichotomic search")
            ;

        core::cli::add_sequential_value_correction_options(desc);

        desc.add_options()
            ("column-generation-subproblem-tree-search-maximal-spaces-queue-size,", po::value<NodeId>(), "set column generation subproblem maximal spaces queue size")
            ("post-process-last-bin-maximum-number-of-items,", po::value<ItemPos>(), "re-optimize the last bin in the post-process only if it contains fewer items")
            ("not-anytime-tree-search-queue-size,", po::value<Counter>(), "")
            ("not-anytime-tree-search-maximal-spaces-queue-size,", po::value<Counter>(), "")
            ("not-anytime-sequential-value-correction-subproblem-tree-search-queue-size,", po::value<Counter>(), "")
            ("not-anytime-sequential-value-correction-subproblem-tree-search-maximal-spaces-queue-size,", po::value<Counter>(), "")
            ("not-anytime-sequential-value-correction-number-of-iterations,", po::value<Counter>(), "")
            ("not-anytime-dichotomic-search-subproblem-tree-search-queue-size,", po::value<Counter>(), "")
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
            instance_builder.set_leftover_mode(vm["leftover-mode"].as<box::LeftoverMode>());
        if (vm.count("leftover-value-type"))
            instance_builder.set_leftover_value_type(vm["leftover-value-type"].as<LeftoverValueType>());
        if (vm.count("leftover-all-bins"))
            instance_builder.set_leftover_all_bins(vm["leftover-all-bins"].as<bool>());
        if (vm.count("static-stability"))
            instance_builder.set_static_stability(vm["static-stability"].as<bool>());
    }

    static void configure_parameters(
            OptimizeParameters& parameters,
            const po::variables_map& vm)
    {
        if (vm.count("use-dual-feasible-functions"))
            parameters.use_dual_feasible_functions = vm["use-dual-feasible-functions"].as<bool>();
        if (vm.count("use-tree-search"))
            parameters.use_tree_search = vm["use-tree-search"].as<bool>();
        if (vm.count("use-tree-search-maximal-spaces"))
            parameters.use_tree_search_maximal_spaces = vm["use-tree-search-maximal-spaces"].as<bool>();
        if (vm.count("use-sequential-value-correction"))
            parameters.use_sequential_value_correction = vm["use-sequential-value-correction"].as<bool>();
        if (vm.count("use-column-generation"))
            parameters.use_column_generation = vm["use-column-generation"].as<bool>();
        if (vm.count("use-dichotomic-search"))
            parameters.use_dichotomic_search = vm["use-dichotomic-search"].as<bool>();

        if (vm.count("column-generation-subproblem-tree-search-maximal-spaces-queue-size"))
            parameters.column_generation_subproblem_tree_search_maximal_spaces_queue_size = vm["column-generation-subproblem-tree-search-maximal-spaces-queue-size"].as<NodeId>();
        if (vm.count("post-process-last-bin-maximum-number-of-items"))
            parameters.post_process_last_bin_maximum_number_of_items = vm["post-process-last-bin-maximum-number-of-items"].as<ItemPos>();
        if (vm.count("not-anytime-tree-search-queue-size"))
            parameters.not_anytime_tree_search_queue_size = vm["not-anytime-tree-search-queue-size"].as<Counter>();
        if (vm.count("not-anytime-tree-search-maximal-spaces-queue-size"))
            parameters.not_anytime_tree_search_maximal_spaces_queue_size = vm["not-anytime-tree-search-maximal-spaces-queue-size"].as<Counter>();
        if (vm.count("not-anytime-sequential-value-correction-subproblem-tree-search-queue-size"))
            parameters.not_anytime_sequential_value_correction_subproblem_tree_search_queue_size = vm["not-anytime-sequential-value-correction-subproblem-tree-search-queue-size"].as<Counter>();
        if (vm.count("not-anytime-sequential-value-correction-subproblem-tree-search-maximal-spaces-queue-size"))
            parameters.not_anytime_sequential_value_correction_subproblem_tree_search_maximal_spaces_queue_size = vm["not-anytime-sequential-value-correction-subproblem-tree-search-maximal-spaces-queue-size"].as<Counter>();
        if (vm.count("not-anytime-dichotomic-search-subproblem-tree-search-queue-size"))
            parameters.not_anytime_dichotomic_search_subproblem_tree_search_queue_size = vm["not-anytime-dichotomic-search-subproblem-tree-search-queue-size"].as<Counter>();
    }

    static Output optimize(
            const Instance& instance,
            const OptimizeParameters& parameters)
    {
        return packingsolver::box::optimize(instance, parameters);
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
    return core::cli::run_cli<BoxCli>(argc, argv, FUNC_SIGNATURE);
}
