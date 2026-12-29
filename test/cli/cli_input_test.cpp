#include "core/cli.hpp"

#include <gtest/gtest.h>

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>

#include <fstream>
#include <sstream>
#include <string>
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
    argv.push_back("cli_input_test");
    argv.insert(argv.end(), args.begin(), args.end());
    po::variables_map vm;
    po::store(po::parse_command_line((int)argv.size(), argv.data(), desc), vm);
    po::notify(vm);
    return vm;
}

po::options_description input_options()
{
    po::options_description desc("test");
    desc.add_options()
        ("input", po::value<std::string>())
        ("items,i", po::value<std::string>())
        ("bins,b", po::value<std::string>())
        ("defects,d", po::value<std::string>())
        ("parameters", po::value<std::string>())
        ("item-multiply-copies", po::value<ItemPos>())
        ("bin-infinite-x", "")
        ("bin-infinite-y", "")
        ("bin-infinite-copies", "")
        ("bin-unweighted", "")
        ("item-infinite-copies", "")
        ("item-profits-auto", "")
        ("unweighted", "")
        ("no-item-rotation", "")
        ;
    return desc;
}

struct RecordingBuilder
{
    std::vector<std::string>* calls;

    explicit RecordingBuilder(std::vector<std::string>& calls):
        calls(&calls) { }

    void read(const std::string& path)
    {
        calls->push_back("read:" + path);
    }

    void read_item_types(const std::string& path)
    {
        calls->push_back("read_item_types:" + path);
    }

    void read_bin_types(const std::string& path)
    {
        calls->push_back("read_bin_types:" + path);
    }

    void read_defects(const std::string& path)
    {
        calls->push_back("read_defects:" + path);
    }

    void read_parameters(const std::string& path)
    {
        calls->push_back("read_parameters:" + path);
    }

    void multiply_item_types_copies(ItemPos copies)
    {
        calls->push_back("multiply_item_types_copies:" + std::to_string(copies));
    }

    void set_bin_types_infinite_x()
    {
        calls->push_back("set_bin_types_infinite_x");
    }

    void set_bin_types_infinite_y()
    {
        calls->push_back("set_bin_types_infinite_y");
    }

    void set_bin_types_infinite_copies()
    {
        calls->push_back("set_bin_types_infinite_copies");
    }

    void set_item_types_infinite_copies()
    {
        calls->push_back("set_item_types_infinite_copies");
    }

    void set_item_types_oriented()
    {
        calls->push_back("set_item_types_oriented");
    }

    void set_item_types_unweighted()
    {
        calls->push_back("set_item_types_unweighted");
    }

    void set_bin_types_unweighted()
    {
        calls->push_back("set_bin_types_unweighted");
    }

    void set_item_types_profits_auto()
    {
        calls->push_back("set_item_types_profits_auto");
    }
};

struct TempDir
{
    boost::filesystem::path path;

    TempDir():
        path(
                boost::filesystem::temp_directory_path()
                / boost::filesystem::unique_path(
                    "packingsolver-cli-input-%%%%-%%%%"))
    {
        boost::filesystem::create_directories(path);
    }

    ~TempDir()
    {
        boost::filesystem::remove_all(path);
    }

    std::string write_file(
            const std::string& relative_path,
            const std::string& content = "")
    {
        boost::filesystem::path file_path = path / relative_path;
        boost::filesystem::create_directories(file_path.parent_path());
        std::ofstream out(file_path.string());
        out << content;
        return file_path.string();
    }
};

std::vector<std::string> flag_calls(const std::vector<std::string>& calls)
{
    std::vector<std::string> flags;
    for (const std::string& call : calls) {
        if (call.rfind("read_", 0) != 0)
            flags.push_back(call);
    }
    return flags;
}

std::vector<std::string> read_calls(const std::vector<std::string>& calls)
{
    std::vector<std::string> reads;
    for (const std::string& call : calls) {
        if (call.rfind("read", 0) == 0)
            reads.push_back(call);
    }
    return reads;
}

}

TEST(CliInput, DirectItemsFile)
{
    TempDir tmp;
    std::string items = tmp.write_file("direct.csv");
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {
            "--items", items.c_str(),
            "--bins", "explicit-bins.csv",
            });

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxInputHook()));
    EXPECT_EQ(
            (std::vector<std::string>{
                "read_item_types:" + items,
                "read_bin_types:explicit-bins.csv",
                }),
            calls);
}

TEST(CliInput, PrefixItemsFallback)
{
    TempDir tmp;
    tmp.write_file("prefix_items.csv");
    tmp.write_file("prefix_bins.csv");
    tmp.write_file("prefix_defects.csv");
    tmp.write_file("prefix_parameters.csv");
    std::string prefix = (tmp.path / "prefix").string();

    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {"--items", prefix.c_str()});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxStacksInputHook()));
    EXPECT_EQ(
            (std::vector<std::string>{
                "read_item_types:" + prefix + "_items.csv",
                "read_bin_types:" + prefix + "_bins.csv",
                "read_defects:" + prefix + "_defects.csv",
                "read_parameters:" + prefix + "_parameters.csv",
                }),
            calls);
}

TEST(CliInput, SuffixItemsFallback)
{
    TempDir tmp;
    tmp.write_file("prefixitems.csv");
    tmp.write_file("prefixbins.csv");
    tmp.write_file("prefixdefects.csv");
    tmp.write_file("prefixparameters.csv");
    std::string prefix = (tmp.path / "prefix").string();

    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {"--items", prefix.c_str()});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxStacksInputHook()));
    EXPECT_EQ(
            (std::vector<std::string>{
                "read_item_types:" + prefix + "items.csv",
                "read_bin_types:" + prefix + "bins.csv",
                "read_defects:" + prefix + "defects.csv",
                "read_parameters:" + prefix + "parameters.csv",
                }),
            calls);
}

TEST(CliInput, DirectoryItemsFallback)
{
    TempDir tmp;
    tmp.write_file("case/items.csv");
    tmp.write_file("case/bins.csv");
    tmp.write_file("case/defects.csv");
    tmp.write_file("case/parameters.csv");
    std::string directory = (tmp.path / "case").string();

    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {"--items", directory.c_str()});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxStacksInputHook()));
    EXPECT_EQ(
            (std::vector<std::string>{
                "read_item_types:" + directory + "/items.csv",
                "read_bin_types:" + directory + "/bins.csv",
                "read_defects:" + directory + "/defects.csv",
                "read_parameters:" + directory + "/parameters.csv",
                }),
            calls);
}

TEST(CliInput, MissingInput)
{
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_FALSE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxInputHook()));
    EXPECT_NE(std::string::npos, out.str().find("Missing --input or --items."));
    EXPECT_TRUE(calls.empty());
}

TEST(CliInput, InvalidItemsPathUsesSuppliedError)
{
    TempDir tmp;
    std::string missing = (tmp.path / "missing").string();
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {"--items", missing.c_str()});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    try {
        core::cli::read_csv_instance(
                builder, vm, out, desc, "custom invalid path",
                core::cli::BoxInputHook());
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ("custom invalid path", e.what());
    }
}

TEST(CliInput, InputJsonSkipsBuilderFlags)
{
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {
            "--input", "instance.json",
            "--unweighted",
            "--bin-infinite-copies",
            });

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxInputHook()));
    EXPECT_EQ((std::vector<std::string>{"read:instance.json"}), calls);
}

TEST(CliInput, BuilderFlagSupportAndOrder)
{
    TempDir tmp;
    tmp.write_file("case/items.csv");
    tmp.write_file("case/bins.csv");
    std::string directory = (tmp.path / "case").string();
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {
            "--items", directory.c_str(),
            "--item-multiply-copies", "2",
            "--bin-infinite-x",
            "--bin-infinite-y",
            "--bin-infinite-copies",
            "--item-infinite-copies",
            "--no-item-rotation",
            "--unweighted",
            "--bin-unweighted",
            "--item-profits-auto",
            });

    {
        std::vector<std::string> calls;
        RecordingBuilder builder(calls);
        std::ostringstream out;
        EXPECT_TRUE(core::cli::read_csv_instance(
                builder, vm, out, desc, "invalid",
                core::cli::BoxInputHook()));
        EXPECT_EQ(
                (std::vector<std::string>{
                    "set_bin_types_infinite_x",
                    "set_bin_types_infinite_y",
                    "set_bin_types_infinite_copies",
                    "set_item_types_infinite_copies",
                    "set_item_types_oriented",
                    "set_item_types_unweighted",
                    "set_bin_types_unweighted",
                    "set_item_types_profits_auto",
                    }),
                flag_calls(calls));
    }
    {
        std::vector<std::string> calls;
        RecordingBuilder builder(calls);
        std::ostringstream out;
        EXPECT_TRUE(core::cli::read_csv_instance(
                builder, vm, out, desc, "invalid",
                core::cli::RectangleInputHook()));
        EXPECT_EQ(
                (std::vector<std::string>{
                    "multiply_item_types_copies:2",
                    "set_bin_types_infinite_x",
                    "set_bin_types_infinite_y",
                    "set_bin_types_infinite_copies",
                    "set_item_types_infinite_copies",
                    "set_item_types_oriented",
                    "set_item_types_unweighted",
                    "set_bin_types_unweighted",
                    }),
                flag_calls(calls));
    }
    {
        std::vector<std::string> calls;
        RecordingBuilder builder(calls);
        std::ostringstream out;
        EXPECT_TRUE(core::cli::read_csv_instance(
                builder, vm, out, desc, "invalid",
                core::cli::OneDimensionalInputHook()));
        EXPECT_EQ(
                (std::vector<std::string>{
                    "set_bin_types_infinite_copies",
                    "set_item_types_infinite_copies",
                    "set_item_types_unweighted",
                    "set_bin_types_unweighted",
                    }),
                flag_calls(calls));
    }
}

TEST(CliInput, BoxSkipsDefectsFile)
{
    TempDir tmp;
    tmp.write_file("case/items.csv");
    tmp.write_file("case/bins.csv");
    tmp.write_file("case/defects.csv");
    std::string directory = (tmp.path / "case").string();
    po::options_description desc = input_options();
    po::variables_map vm = parse_args(desc, {"--items", directory.c_str()});

    std::vector<std::string> calls;
    RecordingBuilder builder(calls);
    std::ostringstream out;
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder, vm, out, desc, "invalid",
            core::cli::BoxInputHook()));
    for (const std::string& call : calls)
        EXPECT_NE(0u, call.rfind("read_defects:", 0));

    std::vector<std::string> calls_with_defects;
    RecordingBuilder builder_with_defects(calls_with_defects);
    EXPECT_TRUE(core::cli::read_csv_instance(
            builder_with_defects, vm, out, desc, "invalid",
            core::cli::BoxStacksInputHook()));
    bool found_defects = false;
    for (const std::string& call : calls_with_defects)
        if (call.rfind("read_defects:", 0) == 0)
            found_defects = true;
    EXPECT_TRUE(found_defects);
}
