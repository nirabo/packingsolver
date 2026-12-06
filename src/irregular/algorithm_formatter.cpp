#include "packingsolver/irregular/algorithm_formatter.hpp"

#include "core/algorithm_formatter.hpp"

using namespace packingsolver;
using namespace packingsolver::irregular;

struct AlgorithmFormatter::Impl final : packingsolver::core::AlgorithmFormatter<Instance, Solution, packingsolver::irregular::Output, packingsolver::Parameters<Instance, Solution, packingsolver::irregular::Output>>
{
    using Base = packingsolver::core::AlgorithmFormatter<Instance, Solution, packingsolver::irregular::Output, packingsolver::Parameters<Instance, Solution, packingsolver::irregular::Output>>;

    Impl(
            const Instance& instance,
            const packingsolver::Parameters<Instance, Solution, packingsolver::irregular::Output>& parameters,
            packingsolver::irregular::Output& output):
        Base(instance, parameters, output)
    {
    }

    const std::vector<packingsolver::core::Row<Solution>>& family_rows() const override;
    void update_objective_bounds(const Output& output, const std::string& s) override;
    void update_infeasible_bound(const Output& output, const std::string& s) override;
    void update_is_proven_infeasible(const std::string& s) override;
    void update_is_proven_infeasible(
            const std::vector<std::pair<ItemTypeId, ItemPos>>& infeasible_subset,
            const std::string& s);
};

void AlgorithmFormatter::Impl::update_is_proven_infeasible(const std::string& s)
{
    std::vector<std::pair<ItemTypeId, ItemPos>> infeasible_subset;
    for (ItemTypeId item_type_id = 0;
            item_type_id < instance_.number_of_item_types();
            ++item_type_id) {
        ItemPos copies = instance_.item_type(item_type_id).copies;
        if (copies > 0)
            infeasible_subset.push_back({item_type_id, copies});
    }
    Base::update_is_proven_infeasible(infeasible_subset, s);
}

void AlgorithmFormatter::Impl::update_is_proven_infeasible(
        const std::vector<std::pair<ItemTypeId, ItemPos>>& infeasible_subset,
        const std::string& s)
{
    Base::update_is_proven_infeasible(infeasible_subset, s);
}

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
    default:
        break;
    }
}

void AlgorithmFormatter::Impl::update_infeasible_bound(const Output& output, const std::string& s)
{
    if (output.infeasible_subset.empty()) {
        update_is_proven_infeasible(prefix_label(s, output.is_proven_infeasible_label));
    } else {
        update_is_proven_infeasible(
                output.infeasible_subset,
                prefix_label(s, output.is_proven_infeasible_label));
    }
}

const std::vector<packingsolver::core::Row<Solution>>& AlgorithmFormatter::Impl::family_rows() const
{
    using Row = packingsolver::core::Row<Solution>;
    using packingsolver::core::ColumnKind;
    static const std::vector<Row> rows = {
        {Objective::BinPackingWithLeftovers, {
            {12, ColumnKind::Integer, "# bins", "------",
                [](const Solution& solution) { return (double)solution.number_of_bins(); }},
            {12, ColumnKind::Real, "Leftover", "--------",
                [](const Solution& solution) { return solution.leftover_value_orig(); }},
        }},
        {Objective::OpenDimensionX, {
            {12, ColumnKind::Real, "X", "-",
                [](const Solution& solution) { return solution.x_max(); }},
        }},
        {Objective::OpenDimensionY, {
            {12, ColumnKind::Real, "Y", "-",
                [](const Solution& solution) { return solution.y_max(); }},
        }},
        {Objective::OpenDimensionXY, {
            {12, ColumnKind::Real, "XY", "--",
                [](const Solution& solution) { return solution.open_dimension_xy_area(); }},
            {12, ColumnKind::Real, "X", "-",
                [](const Solution& solution) { return solution.x_max(); }},
            {12, ColumnKind::Real, "Y", "-",
                [](const Solution& solution) { return solution.y_max(); }},
        }},
    };
    return rows;
}

AlgorithmFormatter::AlgorithmFormatter(
        const Instance& instance,
        const packingsolver::Parameters<Instance, Solution, packingsolver::irregular::Output>& parameters,
        packingsolver::irregular::Output& output):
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

void AlgorithmFormatter::update_is_proven_infeasible(
        const std::vector<std::pair<ItemTypeId, ItemPos>>& infeasible_subset,
        const std::string& s)
{
    impl_->update_is_proven_infeasible(infeasible_subset, s);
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
        const packingsolver::irregular::Output& output,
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

void AlgorithmFormatter::update_open_dimension_x_bound(shape::LengthDbl x, const std::string& s)
{
    impl_->update_open_dimension_x_bound(x, s);
}

void AlgorithmFormatter::update_open_dimension_y_bound(shape::LengthDbl y, const std::string& s)
{
    impl_->update_open_dimension_y_bound(y, s);
}

