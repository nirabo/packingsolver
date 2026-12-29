#include "core/cli.hpp"
#include "packingsolver/box/optimize.hpp"
#include "packingsolver/box/instance_builder.hpp"

#include <gtest/gtest.h>

#include <boost/program_options.hpp>

#include <vector>

using namespace packingsolver;

namespace
{

namespace po = boost::program_options;

po::variables_map parse_args(
        po::options_description& desc,
        std::vector<const char*> args)
{
    std::vector<const char*> argv;
    argv.push_back("cli_args_test");
    argv.insert(argv.end(), args.begin(), args.end());
    po::variables_map vm;
    po::store(po::parse_command_line((int)argv.size(), argv.data(), desc), vm);
    po::notify(vm);
    return vm;
}

}

TEST(CliArgs, CommonFields)
{
    po::options_description desc("test");
    desc.add_options()
        ("time-limit,t", po::value<double>())
        ("verbosity-level,v", po::value<int>())
        ("log,l", po::value<std::string>())
        ("log-to-stderr,w", "Write log in stderr")
        ("column-generation-messages", po::value<std::string>())
        ("output,o", po::value<std::string>())
        ("certificate,c", po::value<std::string>())
        ("only-write-at-the-end,e", "Only write output and certificate files at the end")
        ;
    po::variables_map vm = parse_args(desc, {
            "--time-limit", "3.5",
            "--verbosity-level", "2",
            "--log", "cli.log",
            "--log-to-stderr",
            "--column-generation-messages", "cg.txt",
            "--output", "out.json",
            "--certificate", "cert.txt",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::BoxHook());

    EXPECT_DOUBLE_EQ(3.5, parameters.timer.time_limit());
    EXPECT_EQ(2, parameters.verbosity_level);
    EXPECT_TRUE(parameters.messages_to_stdout);
    EXPECT_EQ("cli.log", parameters.log_path);
    EXPECT_TRUE(parameters.log_to_stderr);
    EXPECT_EQ("cg.txt", parameters.column_generation_messages_path);
    EXPECT_TRUE(parameters.write_json_output);
}

TEST(CliArgs, LogToStderrOff)
{
    po::options_description desc("test");
    desc.add_options()
        ("log-to-stderr,w", "Write log in stderr")
        ;
    po::variables_map vm = parse_args(desc, {});

    box::OptimizeParameters parameters;
    core::cli::read_common_parameters(parameters, vm);

    EXPECT_FALSE(parameters.log_to_stderr);
    EXPECT_FALSE(parameters.write_json_output);
}

TEST(CliArgs, OnlyWriteAtEndLeavesCallback)
{
    po::options_description desc("test");
    desc.add_options()
        ("only-write-at-the-end,e", "Only write output and certificate files at the end")
        ;
    po::variables_map vm = parse_args(desc, {"--only-write-at-the-end"});

    box::OptimizeParameters parameters;
    bool sentinel_called = false;
    parameters.new_solution_callback = [&sentinel_called](const box::Output&) {
        sentinel_called = true;
    };
    core::cli::read_common_parameters(parameters, vm);

    box::InstanceBuilder instance_builder;
    box::Instance instance = instance_builder.build();
    box::Output output(instance);
    parameters.new_solution_callback(output);
    EXPECT_TRUE(sentinel_called);
}

TEST(CliArgs, CallbackReplacedWithoutOnlyWriteAtEnd)
{
    po::options_description desc("test");
    desc.add_options()
        ("only-write-at-the-end,e", "Only write output and certificate files at the end")
        ;
    po::variables_map vm = parse_args(desc, {});

    box::OptimizeParameters parameters;
    bool sentinel_called = false;
    parameters.new_solution_callback = [&sentinel_called](const box::Output&) {
        sentinel_called = true;
    };
    core::cli::read_common_parameters(parameters, vm);

    box::InstanceBuilder instance_builder;
    box::Instance instance = instance_builder.build();
    box::Output output(instance);
    parameters.new_solution_callback(output);
    EXPECT_FALSE(sentinel_called);
}

TEST(CliArgs, BoxHook)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::BoxHook());

    EXPECT_EQ("tree.json", parameters.json_search_tree_path);
    EXPECT_EQ("", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("", parameters.milp_logs_prefix);
    EXPECT_EQ("", parameters.mps_prefix);
}

TEST(CliArgs, BoxStacksHookLeavesFamilyFieldsEmpty)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::BoxStacksHook());

    EXPECT_EQ("", parameters.json_search_tree_path);
    EXPECT_EQ("", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("", parameters.milp_logs_prefix);
    EXPECT_EQ("", parameters.mps_prefix);
}

TEST(CliArgs, RectangleHook)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::RectangleHook());

    EXPECT_EQ("tree.json", parameters.json_search_tree_path);
    EXPECT_EQ("dual", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("", parameters.milp_logs_prefix);
    EXPECT_EQ("", parameters.mps_prefix);
}

TEST(CliArgs, RectangleguillotineHook)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::RectangleguillotineHook());

    EXPECT_EQ("tree.json", parameters.json_search_tree_path);
    EXPECT_EQ("dual", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("milp", parameters.milp_logs_prefix);
    EXPECT_EQ("", parameters.mps_prefix);
}

TEST(CliArgs, IrregularHook)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::IrregularHook());

    EXPECT_EQ("tree.json", parameters.json_search_tree_path);
    EXPECT_EQ("dual", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("milp", parameters.milp_logs_prefix);
    EXPECT_EQ("", parameters.mps_prefix);
}

TEST(CliArgs, OneDimensionalHook)
{
    po::options_description desc("test");
    desc.add_options()
        ("dual-pricing-instances-prefix", po::value<std::string>())
        ("milp-logs-prefix", po::value<std::string>())
        ("mps-prefix", po::value<std::string>())
        ("json-search-tree", po::value<std::string>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--dual-pricing-instances-prefix", "dual",
            "--milp-logs-prefix", "milp",
            "--mps-prefix", "mps",
            "--json-search-tree", "tree.json",
            });

    box::OptimizeParameters parameters;
    core::cli::read_parameters<box::Instance, box::Solution, box::Output>(
            parameters, vm, core::cli::OneDimensionalHook());

    EXPECT_EQ("", parameters.json_search_tree_path);
    EXPECT_EQ("", parameters.dual_pricing_instances_prefix);
    EXPECT_EQ("milp", parameters.milp_logs_prefix);
    EXPECT_EQ("mps", parameters.mps_prefix);
}
