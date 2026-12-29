#include "packingsolver/boxstacks/optimize.hpp"
#include "packingsolver/boxstacks/post_process.hpp"
#include "packingsolver/boxstacks/instance_builder.hpp"
#include "core/cli.hpp"

#include <boost/program_options.hpp>

using namespace packingsolver;
using namespace packingsolver::boxstacks;
namespace po = boost::program_options;

int main(int argc, char *argv[])
{
    try {
        // Parse program options
        po::options_description desc("Allowed options");
        desc.add_options()
            (",h", "Produce help message")

            ("input,", po::value<std::string>(), "Input path (JSON format; alternative to --items/--bins/--defects/--parameters)")
            ("items,i", po::value<std::string>(), "Items path")
            ("bins,b", po::value<std::string>(), "Bins path")
            ("defects,d", po::value<std::string>(), "Defects path")
            ("parameters", po::value<std::string>(), "Parameters path")

            ("bin-infinite-x", "")
            ("bin-infinite-y", "")
            ("bin-infinite-copies", "")
            ("bin-unweighted", "")
            ("item-infinite-copies", "")
            ("item-profits-auto", "")
            ("unweighted", "")
            ("no-item-rotation", "")

            ("objective,f", po::value<Objective>(), "Objective")
            ("leftover-mode,", po::value<boxstacks::LeftoverMode>(), "Leftover mode (bin-packing-with-leftovers): X, Y, XY, XYCut, Staircase")
            ("leftover-value-type,", po::value<LeftoverValueType>(), "Leftover value type (bin-packing-with-leftovers): area, depth")
            ("leftover-all-bins", po::value<bool>(), "also compare the leftover values of all the bins")

            ("unloading-constraint,", po::value<rectangle::UnloadingConstraint>(), "")

            ("output,o", po::value<std::string>(), "Output path")
            ("certificate,c", po::value<std::string>(), "Certificate path")
            ("log,l", po::value<std::string>(), "Log path")
            ("time-limit,t", po::value<double>(), "Time limit in seconds")
            ("seed,s", po::value<Seed>(), "Seed (not used)")
            ("only-write-at-the-end,e", "Only write output and certificate files at the end")
            ("verbosity-level,v", po::value<int>(), "Verbosity level")
            ("log-to-stderr,w", "Write log in stderr")

            ("memory-limit,", po::value<Megabytes>(), "Memory limit in mebibytes (default: unlimited)")

            ("linear-programming-solver,", po::value<columngenerationsolver::SolverName>(), "set linear programming solver")
            ("optimization-mode,", po::value<OptimizationMode>(), "set optimization mode")
            ("reduce,", po::value<bool>(), "enable/disable instance reduction (preprocessing)")
            ("use-box-bounds,", po::value<bool>(), "enable/disable the box relaxation bound")
            ("sequential-value-correction-restrict-bin-types,", po::value<bool>(), "")
            ("sequential-value-correction-scarce-item-types-profit-factor-exponent,", po::value<double>(), "")
            ("sequential-value-correction-initial-profit-relative-space-factor,", po::value<double>(), "")
            ("sequential-value-correction-minimum-fill-rate-spread,", po::value<double>(), "")
            ("sequential-value-correction-maximum-number-of-iterations-without-improvement,", po::value<Counter>(), "")
            ("column-generation-subproblem-tree-search-queue-size,", po::value<NodeId>(), "set column generation subproblem queue size")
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
        po::variables_map vm;
        po::store(po::parse_command_line(argc, argv, desc), vm);
        if (vm.count("help")) {
            std::cout << desc << std::endl;;
            return 1;
        }
        try {
            po::notify(vm);
        } catch (const po::required_option& e) {
            std::cout << desc << std::endl;;
            return 1;
        }

        // Build instance.

        InstanceBuilder instance_builder;
        if (!core::cli::read_csv_instance(
                    instance_builder,
                    vm,
                    std::cout,
                    desc,
                    FUNC_SIGNATURE,
                    core::cli::BoxStacksInputHook())) {
            return 1;
        }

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

        Instance instance = instance_builder.build();

        // Read algorithm parameters.

#if XPRESS_FOUND
        if (optimize_parameters.solver_name
                == columngenerationsolver::SolverName::Xpress)
            XPRSinit(NULL);
#endif

        OptimizeParameters parameters;
        core::cli::read_parameters<Instance, Solution, boxstacks::Output>(
                parameters, vm, core::cli::BoxStacksHook());
        if (vm.count("linear-programming-solver"))
            parameters.linear_programming_solver_name = vm["linear-programming-solver"].as<columngenerationsolver::SolverName>();
        if (vm.count("optimization-mode"))
            parameters.optimization_mode = vm["optimization-mode"].as<OptimizationMode>();
        if (vm.count("memory-limit"))
            parameters.memory_limit_megabytes = vm["memory-limit"].as<Megabytes>();
        if (vm.count("reduce"))
            parameters.reduction_parameters.reduce = vm["reduce"].as<bool>();
        if (vm.count("use-box-bounds"))
            parameters.use_box_bounds = vm["use-box-bounds"].as<bool>();
        if (vm.count("sequential-value-correction-restrict-bin-types"))
            parameters.sequential_value_correction_restrict_bin_types = vm["sequential-value-correction-restrict-bin-types"].as<bool>();
        if (vm.count("sequential-value-correction-scarce-item-types-profit-factor-exponent"))
            parameters.sequential_value_correction_scarce_item_types_profit_factor_exponent = vm["sequential-value-correction-scarce-item-types-profit-factor-exponent"].as<double>();
        if (vm.count("sequential-value-correction-initial-profit-relative-space-factor"))
            parameters.sequential_value_correction_initial_profit_relative_space_factor = vm["sequential-value-correction-initial-profit-relative-space-factor"].as<double>();
        if (vm.count("sequential-value-correction-minimum-fill-rate-spread"))
            parameters.sequential_value_correction_minimum_fill_rate_spread = vm["sequential-value-correction-minimum-fill-rate-spread"].as<double>();
        if (vm.count("sequential-value-correction-maximum-number-of-iterations-without-improvement"))
            parameters.sequential_value_correction_maximum_number_of_iterations_without_improvement = vm["sequential-value-correction-maximum-number-of-iterations-without-improvement"].as<Counter>();
        if (vm.count("column-generation-subproblem-tree-search-queue-size"))
            parameters.column_generation_subproblem_tree_search_queue_size = vm["column-generation-subproblem-tree-search-queue-size"].as<NodeId>();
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
        if (vm.count("not-anytime-sequential-value-correction-number-of-iterations"))
            parameters.not_anytime_sequential_value_correction_number_of_iterations = vm["not-anytime-sequential-value-correction-number-of-iterations"].as<Counter>();

        const boxstacks::Output output = optimize(instance, parameters);

        if (vm.count("output"))
            output.write_json_output(vm["output"].as<std::string>());

        Solution solution = output.solution_pool.best();
        if (vm.count("group-identical-bins")) {
            GroupIdenticalBinsOutput gib_output = group_identical_bins(solution);
            solution = gib_output.solution_pool.best();
        }

        if (vm.count("certificate"))
            solution.write(vm["certificate"].as<std::string>());

#if XPRESS_FOUND
        if (optimize_parameters.solver_name
                == columngenerationsolver::SolverName::Xpress)
            XPRSfree();
#endif

        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
