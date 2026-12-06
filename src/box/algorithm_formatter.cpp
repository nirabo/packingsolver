#include "packingsolver/box/algorithm_formatter.hpp"

#include "core/algorithm_formatter.hpp"

using namespace packingsolver;
using namespace packingsolver::box;

struct AlgorithmFormatter::Impl final : packingsolver::core::AlgorithmFormatter<Instance, Solution, packingsolver::box::Output, packingsolver::Parameters<Instance, Solution, packingsolver::box::Output>>
{
    using Base = packingsolver::core::AlgorithmFormatter<Instance, Solution, packingsolver::box::Output, packingsolver::Parameters<Instance, Solution, packingsolver::box::Output>>;

    Impl(
            const Instance& instance,
            const packingsolver::Parameters<Instance, Solution, packingsolver::box::Output>& parameters,
            packingsolver::box::Output& output):
        Base(instance, parameters, output)
    {
    }

    const std::vector<packingsolver::core::Row<Solution>>& family_rows() const override;
    void update_objective_bounds(const Output& output, const std::string& s) override;
};

void AlgorithmFormatter::Impl::update_objective_bounds(const Output& output, const std::string& s)
{
    Base::update_objective_bounds(output, s);
    switch (instance_.objective()) {
    case Objective::OpenDimensionX:
        update_open_dimension_x_bound(output.open_dimension_x_bound, prefix_label(s, output.open_dimension_x_bound_label));
        break;
    case Objective::OpenDimensionY:
        update_open_dimension_y_bound(output.open_dimension_y_bound, prefix_label(s, output.open_dimension_y_bound_label));
        break;
    case Objective::OpenDimensionZ:
        update_open_dimension_z_bound(output.open_dimension_z_bound, prefix_label(s, output.open_dimension_z_bound_label));
        break;
    default:
        break;
    }
}

const std::vector<packingsolver::core::Row<Solution>>& AlgorithmFormatter::Impl::family_rows() const
{
    using Row = packingsolver::core::Row<Solution>;
    using packingsolver::core::ColumnKind;
    static const std::vector<Row> rows = {
        {Objective::BinPackingWithLeftovers, {
            {12, ColumnKind::Real, "Waste", "-----",
                [](const Solution& solution) { return solution.waste(); }},
            {12, ColumnKind::Percent, "Waste (%)", "---------",
                [](const Solution& solution) { return solution.waste_percentage(); }},
        }},
        {Objective::OpenDimensionX, {
            {12, ColumnKind::Real, "X", "-",
                [](const Solution& solution) { return solution.x_max(); }},
        }},
        {Objective::OpenDimensionY, {
            {12, ColumnKind::Real, "Y", "-",
                [](const Solution& solution) { return solution.y_max(); }},
        }},
        {Objective::OpenDimensionZ, {
            {12, ColumnKind::Real, "Z", "-",
                [](const Solution& solution) { return solution.z_max(); }},
        }},
    };
    return rows;
}

AlgorithmFormatter::AlgorithmFormatter(
        const Instance& instance,
        const packingsolver::Parameters<Instance, Solution, packingsolver::box::Output>& parameters,
        packingsolver::box::Output& output):
    impl_(new Impl(instance, parameters, output))
{
}

AlgorithmFormatter::~AlgorithmFormatter() = default;

void AlgorithmFormatter::start()
{
    impl_->start();
}

void AlgorithmFormatter::print_header()
{
    if (!impl_->print_header_for())
        impl_->throw_unsupported(FUNC_SIGNATURE);
}

void AlgorithmFormatter::print(const std::string& s)
{
    if (!impl_->print_for(s))
        impl_->throw_unsupported(FUNC_SIGNATURE);
}

void AlgorithmFormatter::update_solution(const Solution& solution, const std::string& s)
{
    impl_->update_solution(solution, s);
}

void AlgorithmFormatter::update_is_proven_infeasible(const std::string& s)
{
    impl_->update_is_proven_infeasible(s);
}

void AlgorithmFormatter::update_knapsack_bound(Profit profit, const std::string& s)
{
    impl_->update_knapsack_bound(profit, s);
}

void AlgorithmFormatter::update_bin_packing_bound(BinPos number_of_bins, const std::string& s)
{
    impl_->update_bin_packing_bound(number_of_bins, s);
}

void AlgorithmFormatter::update_cutting_cost_bound(Profit cutting_cost, const std::string& s)
{
    impl_->update_cutting_cost_bound(cutting_cost, s);
}

void AlgorithmFormatter::update_variable_sized_bin_packing_bound(Profit cost, const std::string& s)
{
    impl_->update_variable_sized_bin_packing_bound(cost, s);
}

void AlgorithmFormatter::update_bounds(
        const packingsolver::box::Output& output,
        const std::string& s)
{
    impl_->update_bounds(output, s);
}

void AlgorithmFormatter::end()
{
    impl_->end();
}

std::atomic<bool>& AlgorithmFormatter::end_boolean()
{
    return impl_->end_boolean();
}

void AlgorithmFormatter::update_solution_leftovers(const Solution& solution, const std::string& s)
{
    impl_->update_solution_leftovers(solution, s);
}

void AlgorithmFormatter::update_open_dimension_x_bound(Length x, const std::string& s)
{
    impl_->update_open_dimension_x_bound(x, s);
}

void AlgorithmFormatter::update_open_dimension_y_bound(Length y, const std::string& s)
{
    impl_->update_open_dimension_y_bound(y, s);
}

void AlgorithmFormatter::update_open_dimension_z_bound(Length z, const std::string& s)
{
    impl_->update_open_dimension_z_bound(z, s);
}

