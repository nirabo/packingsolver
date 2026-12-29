#include "core/cli.hpp"

#include <gtest/gtest.h>

#include <boost/program_options.hpp>

#include <sstream>
#include <string>
#include <vector>

using namespace packingsolver;

namespace
{

namespace po = boost::program_options;

std::vector<std::string> events;

struct FakeInstance
{
};

struct FakeSolution
{
    int tag = 0;

    void write(const std::string& path) const
    {
        events.push_back("solution.write:" + path);
    }
};

struct FakeOutput
{
    struct SolutionPool
    {
        FakeSolution solution;

        FakeSolution best() const { return solution; }
    } solution_pool;

    void write_json_output(const std::string& path) const
    {
        events.push_back("output.write_json_output:" + path);
    }
};

struct FakeReductionParameters
{
    bool reduce = false;
};

struct FakeParameters:
    packingsolver::Parameters<FakeInstance, FakeSolution, FakeOutput>
{
    columngenerationsolver::SolverName linear_programming_solver_name
        = columngenerationsolver::SolverName::CLP;
    OptimizationMode optimization_mode = OptimizationMode::Anytime;
    Megabytes memory_limit_megabytes = 0;
    FakeReductionParameters reduction_parameters;
    bool sequential_value_correction_restrict_bin_types = false;
    double sequential_value_correction_scarce_item_types_profit_factor_exponent = 0.0;
    double sequential_value_correction_initial_profit_relative_space_factor = 0.0;
    double sequential_value_correction_minimum_fill_rate_spread = 0.0;
    Counter sequential_value_correction_maximum_number_of_iterations_without_improvement = 0;
    NodeId column_generation_subproblem_tree_search_queue_size = 0;
    Counter not_anytime_sequential_value_correction_number_of_iterations = 0;
};

struct FakeInstanceBuilder
{
    void read(const std::string& path)
    {
        events.push_back("builder.read:" + path);
    }

    void read_item_types(const std::string& path)
    {
        events.push_back("builder.read_item_types:" + path);
    }

    void read_bin_types(const std::string& path)
    {
        events.push_back("builder.read_bin_types:" + path);
    }

    void read_parameters(const std::string& path)
    {
        events.push_back("builder.read_parameters:" + path);
    }

    FakeInstance build()
    {
        events.push_back("builder.build");
        return FakeInstance();
    }
};

struct FakeParametersHook
{
    template <typename Parameters>
    void operator()(
            Parameters&,
            const po::variables_map&) const
    {
        events.push_back("parameters_hook");
    }
};

struct FakeInputHook
{
    template <typename InstanceBuilder>
    void operator()(
            InstanceBuilder&,
            const po::variables_map&,
            const std::string&) const
    {
    }
};

struct FakeCli
{
    using Instance = FakeInstance;
    using Solution = FakeSolution;
    using Output = FakeOutput;
    using OptimizeParameters = FakeParameters;
    using InstanceBuilder = FakeInstanceBuilder;
    using ParametersHook = FakeParametersHook;
    using UsesCsvInput = std::false_type;

    static void register_options(po::options_description& desc)
    {
        desc.add_options()
            ("help", "Produce help message")
            ("input,i", po::value<std::string>()->required(), "Input path")
            ("output,o", po::value<std::string>(), "Output path")
            ("certificate,c", po::value<std::string>(), "Certificate path")
            ("time-limit,t", po::value<double>(), "Time limit in seconds")
            ;
    }

    static void configure_builder(
            InstanceBuilder&,
            const po::variables_map&)
    {
        events.push_back("configure_builder");
    }

    static void configure_parameters(
            OptimizeParameters&,
            const po::variables_map&)
    {
        events.push_back("configure_parameters");
    }

    static Output optimize(
            const Instance&,
            const OptimizeParameters&)
    {
        events.push_back("optimize");
        FakeOutput output;
        output.solution_pool.solution.tag = 11;
        return output;
    }

    static Solution post_process(
            Solution solution,
            const po::variables_map&)
    {
        events.push_back("post_process");
        solution.tag = 22;
        return solution;
    }
};

struct FakeCsvCli:
    FakeCli
{
    using UsesCsvInput = std::true_type;
    using InputHook = FakeInputHook;

    static std::string invalid_path_error(const std::string& main_signature)
    {
        return main_signature;
    }

    static void register_options(po::options_description& desc)
    {
        desc.add_options()
            ("input", po::value<std::string>())
            ("items,i", po::value<std::string>())
            ("bins,b", po::value<std::string>())
            ("parameters", po::value<std::string>())
            ;
    }
};

int invoke(
        const std::vector<std::string>& args,
        const std::string& main_signature = "test-main-signature")
{
    std::vector<char*> argv;
    for (const std::string& arg : args)
        argv.push_back(const_cast<char*>(arg.c_str()));
    return core::cli::run_cli<FakeCli>(
            (int)argv.size(), argv.data(), main_signature);
}

int invoke_csv(
        const std::vector<std::string>& args,
        const std::string& main_signature = "test-main-signature")
{
    std::vector<char*> argv;
    for (const std::string& arg : args)
        argv.push_back(const_cast<char*>(arg.c_str()));
    return core::cli::run_cli<FakeCsvCli>(
            (int)argv.size(), argv.data(), main_signature);
}

struct StreamCapture
{
    std::ostringstream buffer;
    std::ostream& stream;
    std::streambuf* previous;

    explicit StreamCapture(std::ostream& stream):
        stream(stream),
        previous(stream.rdbuf(buffer.rdbuf()))
    {
    }

    ~StreamCapture()
    {
        stream.rdbuf(previous);
    }
};

po::variables_map parse_args(
        po::options_description& desc,
        const std::vector<std::string>& args)
{
    std::vector<const char*> argv;
    argv.push_back("cli_driver_test");
    for (const std::string& arg : args)
        argv.push_back(arg.c_str());
    po::variables_map vm;
    po::store(po::parse_command_line((int)argv.size(), argv.data(), desc), vm);
    po::notify(vm);
    return vm;
}

}

TEST(CliDriver, RunsFamilyFlow)
{
    events.clear();
    int status = invoke({
            "packingsolver_box",
            "--input", "foo.json",
            "--output", "out.json",
            "--certificate", "cert.csv",
            "--time-limit", "2.5",
            });
    EXPECT_EQ(0, status);
    EXPECT_EQ(
            (std::vector<std::string>{
                "builder.read:foo.json",
                "configure_builder",
                "builder.build",
                "parameters_hook",
                "configure_parameters",
                "optimize",
                "output.write_json_output:out.json",
                "post_process",
                "solution.write:cert.csv",
                }),
            events);
}

TEST(CliDriver, HelpPrintsDescriptionAndReturnsOne)
{
    events.clear();
    StreamCapture capture(std::cout);
    int status = invoke({"packingsolver_box", "--help"});
    EXPECT_EQ(1, status);
    EXPECT_NE(std::string::npos, capture.buffer.str().find("Allowed options"));
    EXPECT_TRUE(events.empty());
}

TEST(CliDriver, MissingRequiredOptionPrintsDescription)
{
    events.clear();
    StreamCapture capture(std::cout);
    int status = invoke({"packingsolver_box"});
    EXPECT_EQ(1, status);
    EXPECT_NE(std::string::npos, capture.buffer.str().find("Allowed options"));
    EXPECT_TRUE(events.empty());
}

TEST(CliDriver, UnknownOptionReportsError)
{
    events.clear();
    StreamCapture capture(std::cerr);
    int status = invoke({"packingsolver_box", "--bogus"});
    EXPECT_EQ(1, status);
    EXPECT_EQ(0u, capture.buffer.str().rfind("Error: ", 0));
    EXPECT_TRUE(events.empty());
}

TEST(CliDriver, MissingCsvInputReturnsOne)
{
    events.clear();
    StreamCapture capture(std::cout);
    int status = invoke_csv({"packingsolver_box"});
    EXPECT_EQ(1, status);
    EXPECT_NE(
            std::string::npos,
            capture.buffer.str().find("Missing --input or --items."));
    EXPECT_TRUE(events.empty());
}

TEST(CliDriver, InvalidItemsPathUsesMainSignature)
{
    events.clear();
    StreamCapture capture(std::cerr);
    int status = invoke_csv({
            "packingsolver_box",
            "--items", "path-that-does-not-exist-for-cli-driver-test",
            }, "main-signature-from-main");
    EXPECT_EQ(1, status);
    EXPECT_EQ(
            "Error: main-signature-from-main\n",
            capture.buffer.str());
    EXPECT_TRUE(events.empty());
}

TEST(CliDriver, CommonOptimizeParameters)
{
    po::options_description desc("test");
    desc.add_options()
        ("linear-programming-solver", po::value<columngenerationsolver::SolverName>())
        ("optimization-mode", po::value<OptimizationMode>())
        ("memory-limit", po::value<Megabytes>())
        ("reduce", po::value<bool>())
        ("sequential-value-correction-restrict-bin-types", po::value<bool>())
        ("sequential-value-correction-scarce-item-types-profit-factor-exponent", po::value<double>())
        ("sequential-value-correction-initial-profit-relative-space-factor", po::value<double>())
        ("sequential-value-correction-minimum-fill-rate-spread", po::value<double>())
        ("sequential-value-correction-maximum-number-of-iterations-without-improvement", po::value<Counter>())
        ("column-generation-subproblem-tree-search-queue-size", po::value<NodeId>())
        ("not-anytime-sequential-value-correction-number-of-iterations", po::value<Counter>())
        ;
    po::variables_map vm = parse_args(desc, {
            "--linear-programming-solver", "HIGHS",
            "--optimization-mode", "not-anytime-deterministic",
            "--memory-limit", "512",
            "--reduce", "0",
            "--sequential-value-correction-restrict-bin-types", "1",
            "--sequential-value-correction-scarce-item-types-profit-factor-exponent", "2.5",
            "--sequential-value-correction-initial-profit-relative-space-factor", "3.5",
            "--sequential-value-correction-minimum-fill-rate-spread", "0.25",
            "--sequential-value-correction-maximum-number-of-iterations-without-improvement", "7",
            "--column-generation-subproblem-tree-search-queue-size", "128",
            "--not-anytime-sequential-value-correction-number-of-iterations", "9",
            });

    FakeParameters parameters;
    core::cli::read_common_optimize_parameters(parameters, vm);

    EXPECT_EQ(columngenerationsolver::SolverName::Highs,
            parameters.linear_programming_solver_name);
    EXPECT_EQ(OptimizationMode::NotAnytimeDeterministic,
            parameters.optimization_mode);
    EXPECT_EQ(512, parameters.memory_limit_megabytes);
    EXPECT_FALSE(parameters.reduction_parameters.reduce);
    EXPECT_TRUE(parameters.sequential_value_correction_restrict_bin_types);
    EXPECT_DOUBLE_EQ(2.5,
            parameters.sequential_value_correction_scarce_item_types_profit_factor_exponent);
    EXPECT_DOUBLE_EQ(3.5,
            parameters.sequential_value_correction_initial_profit_relative_space_factor);
    EXPECT_DOUBLE_EQ(0.25,
            parameters.sequential_value_correction_minimum_fill_rate_spread);
    EXPECT_EQ(7,
            parameters.sequential_value_correction_maximum_number_of_iterations_without_improvement);
    EXPECT_EQ(128,
            parameters.column_generation_subproblem_tree_search_queue_size);
    EXPECT_EQ(9,
            parameters.not_anytime_sequential_value_correction_number_of_iterations);
}
