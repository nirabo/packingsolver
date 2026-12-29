#include "packingsolver/rectangle/optimize.hpp"
#include "packingsolver/rectangle/post_process.hpp"
#include "packingsolver/rectangle/instance_builder.hpp"
#include "core/cli.hpp"

#include <boost/program_options.hpp>

using namespace packingsolver;
using namespace packingsolver::rectangle;
namespace po = boost::program_options;

namespace
{

struct RectangleCli
{
    using Instance = rectangle::Instance;
    using Solution = rectangle::Solution;
    using Output = rectangle::Output;
    using OptimizeParameters = rectangle::OptimizeParameters;
    using InstanceBuilder = rectangle::InstanceBuilder;
    using ParametersHook = core::cli::RectangleHook;
    using InputHook = core::cli::RectangleInputHook;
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
                "Input path (JSON format; alternative to --items/--bins/--defects/--parameters, required for instances using resources)");

        core::cli::add_builder_flag_options(
                desc,
                false,
                true);

        desc.add_options()
            ("objective,f", po::value<Objective>(), "Objective")
            ("unloading-constraint,", po::value<rectangle::UnloadingConstraint>(), "")
            ("item-item-minimum-spacing,", po::value<Length>(), "minimum spacing between two items of a bin")
            ("leftover-mode,", po::value<rectangle::LeftoverMode>(), "")
            ("leftover-value-type,", po::value<LeftoverValueType>(), "Leftover value type (bin-packing-with-leftovers): area, depth")
            ("leftover-all-bins", po::value<bool>(), "also compare the leftover values of all the bins")
            ;

        core::cli::add_output_log_options(desc);

        desc.add_options()
            ("column-generation-messages,", po::value<std::string>(), "Path of the file to write the messages of the column generation to")
            ("dual-pricing-instances-prefix,", po::value<std::string>(), "Prefix of the files to export the instances of the dual pricing calls of the column generation to")
            ;

        core::cli::add_run_control_options(
                desc,
                "Seed (not used)");

        desc.add_options()
            ("log2stderr,w", "Write log in stderr")
            ("json-search-tree", po::value<std::string>(), "JSON search tree path")
            ("memory-limit,", po::value<Megabytes>(), "Memory limit in mebibytes (default: unlimited)")
            ("linear-programming-solver,", po::value<columngenerationsolver::SolverName>(), "set linear programming solver")
            ("optimization-mode,", po::value<OptimizationMode>(), "set optimization mode")
            ("reduce,", po::value<bool>(), "enable/disable instance reduction (preprocessing)")
            ("use-dual-feasible-functions,", po::value<bool>(), "force running the dual feasible functions bound/infeasibility check even if the instance has more items than the default criterion allows")
            ("use-bar-relaxation,", po::value<bool>(), "force running the bar relaxation bound even if the instance's bin type is larger than the default criterion allows")
            ("use-tree-search,", po::value<bool>(), "enable tree search algorithm")
            ("use-tree-search-maximal-spaces,", po::value<bool>(), "enable tree search with maximal spaces")
            ("use-sequential-value-correction,", po::value<bool>(), "enable sequential-value-correction")
            ("use-column-generation,", po::value<bool>(), "enable column-generation")
            ("use-dichotomic-search,", po::value<bool>(), "enable dichotomic search")
            ("use-benders-decomposition,", po::value<bool>(), "enable Benders decomposition algorithm")
            ("use-benders-decomposition-contiguity,", po::value<bool>(), "enable contiguity-master Benders decomposition algorithm")
            ("benders-decomposition-subproblem-use-benders-decomposition-contiguity,", po::value<bool>(), "use the contiguity-master Benders decomposition in the subproblems of the Benders decomposition")
            ("benders-decomposition-subproblem-use-tree-search-packing-classes,", po::value<bool>(), "use the tree search on packing classes in the subproblems of the Benders decomposition")
            ("use-tree-search-packing-classes,", po::value<bool>(), "enable tree search on packing classes algorithm")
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
        if (vm.count("unloading-constraint"))
            instance_builder.set_unloading_constraint(vm["unloading-constraint"].as<UnloadingConstraint>());
        if (vm.count("item-item-minimum-spacing"))
            instance_builder.set_item_item_minimum_spacing(vm["item-item-minimum-spacing"].as<Length>());
        if (vm.count("leftover-mode"))
            instance_builder.set_leftover_mode(vm["leftover-mode"].as<LeftoverMode>());
        if (vm.count("leftover-value-type"))
            instance_builder.set_leftover_value_type(vm["leftover-value-type"].as<LeftoverValueType>());
        if (vm.count("leftover-all-bins"))
            instance_builder.set_leftover_all_bins(vm["leftover-all-bins"].as<bool>());
    }

    static void configure_parameters(
            OptimizeParameters& parameters,
            const po::variables_map& vm)
    {
        if (vm.count("use-dual-feasible-functions"))
            parameters.use_dual_feasible_functions = vm["use-dual-feasible-functions"].as<bool>();
        if (vm.count("use-bar-relaxation"))
            parameters.use_bar_relaxation = vm["use-bar-relaxation"].as<bool>();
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
        if (vm.count("use-benders-decomposition"))
            parameters.use_benders_decomposition = vm["use-benders-decomposition"].as<bool>();
        if (vm.count("use-benders-decomposition-contiguity"))
            parameters.use_benders_decomposition_contiguity = vm["use-benders-decomposition-contiguity"].as<bool>();
        if (vm.count("benders-decomposition-subproblem-use-benders-decomposition-contiguity"))
            parameters.benders_decomposition_subproblem_use_benders_decomposition_contiguity = vm["benders-decomposition-subproblem-use-benders-decomposition-contiguity"].as<bool>();
        if (vm.count("benders-decomposition-subproblem-use-tree-search-packing-classes"))
            parameters.benders_decomposition_subproblem_use_tree_search_packing_classes = vm["benders-decomposition-subproblem-use-tree-search-packing-classes"].as<bool>();
        if (vm.count("use-tree-search-packing-classes"))
            parameters.use_tree_search_packing_classes = vm["use-tree-search-packing-classes"].as<bool>();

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
        return packingsolver::rectangle::optimize(instance, parameters);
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
    return core::cli::run_cli<RectangleCli>(argc, argv, FUNC_SIGNATURE);
}
