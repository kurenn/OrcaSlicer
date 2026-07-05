#include <catch2/catch_all.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/calib.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

// The width-resolution getters are protected; expose them so the resolution can be asserted directly.
struct PaPatternProbe : public CalibPressureAdvancePattern
{
    using CalibPressureAdvancePattern::CalibPressureAdvancePattern;
    using CalibPressureAdvancePattern::line_width;
    using CalibPressureAdvancePattern::line_width_first_layer;
};

} // namespace

TEST_CASE("Zero calibration line width resolves to a positive default", "[Calib][Regression]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"line_width", "0"},
        {"initial_layer_line_width", "0"},
    });

    Model model;
    model.add_object("cube", "", make_cube(20, 20, 20))->add_instance();

    Calib_Params params;
    params.mode = CalibMode::Calib_PA_Pattern;

    PaPatternProbe pattern(params, config, /* is_bbl_machine */ true, *model.objects.front(), Vec3d(0, 0, 0));

    REQUIRE(pattern.line_width() > 0.);
    REQUIRE(pattern.line_width_first_layer() > 0.);
}

TEST_CASE("Ironing grid generation with default range produces a 10x10 grid", "[Calib][Ironing]")
{
    Calib_Params params;
    params.start = 10;
    params.end = 100;
    params.step = 10;
    params.flow_start = 10;
    params.flow_end = 100;
    params.flow_step = 10;

    auto grid = generate_ironing_grid(params);

    REQUIRE(grid.points.size() == 100);
    REQUIRE(grid.n_speed == 10);
    REQUIRE(grid.n_flow == 10);
    REQUIRE_THAT(grid.points.front().speed, WithinAbs(10., 1e-6));
    REQUIRE_THAT(grid.points.front().flow, WithinAbs(10., 1e-6));
    REQUIRE_THAT(grid.points.back().speed, WithinAbs(100., 1e-6));
    REQUIRE_THAT(grid.points.back().flow, WithinAbs(100., 1e-6));

    // speed is the inner (column) axis
    REQUIRE_THAT(grid.points[1].speed, WithinAbs(20., 1e-6));
    REQUIRE_THAT(grid.points[1].flow, WithinAbs(10., 1e-6));

    // flow is the outer (row) axis
    REQUIRE_THAT(grid.points[10].speed, WithinAbs(10., 1e-6));
    REQUIRE_THAT(grid.points[10].flow, WithinAbs(20., 1e-6));
}

TEST_CASE("Ironing grid generation clips non-integral endpoint", "[Calib][Ironing]")
{
    Calib_Params params;
    params.start = 10;
    params.end = 95;
    params.step = 10;
    params.flow_start = 10;
    params.flow_end = 100;
    params.flow_step = 10;

    auto grid = generate_ironing_grid(params);

    REQUIRE(grid.points.size() == 9 * 10);
    REQUIRE(grid.n_speed == 9);
    REQUIRE_THAT(grid.points[8].speed, WithinAbs(90., 1e-6));
}

TEST_CASE("Ironing grid generation includes endpoint under float error", "[Calib][Ironing]")
{
    Calib_Params params;
    params.start = 10;
    params.end = 100;
    params.step = 30;
    params.flow_start = 10;
    params.flow_end = 100;
    params.flow_step = 10;

    auto grid = generate_ironing_grid(params);

    REQUIRE(grid.points.size() == 4 * 10);
    REQUIRE_THAT(grid.points[0].speed, WithinAbs(10., 1e-6));
    REQUIRE_THAT(grid.points[1].speed, WithinAbs(40., 1e-6));
    REQUIRE_THAT(grid.points[2].speed, WithinAbs(70., 1e-6));
    REQUIRE_THAT(grid.points[3].speed, WithinAbs(100., 1e-6));
}

TEST_CASE("Ironing grid generation does not overshoot a non-integral range end", "[Calib][Ironing]")
{
    Calib_Params params;
    params.start = 10;
    params.end = 100;
    params.step = 10;
    params.flow_start = 70.0005;
    params.flow_end = 100;
    params.flow_step = 10;

    auto grid = generate_ironing_grid(params);

    // The EPSILON-inclusive count must not emit a flow above the requested end (and the coPercent max).
    REQUIRE(grid.n_flow == 3);
    REQUIRE_THAT(grid.points.back().flow, WithinAbs(90.0005, 1e-6));
}

TEST_CASE("Ironing grid generation rejects grids above the point cap", "[Calib][Ironing]")
{
    Calib_Params params;
    params.start = 10;
    params.end = 100;
    params.step = 0.1;
    params.flow_start = 10;
    params.flow_end = 100;
    params.flow_step = 10;

    REQUIRE(generate_ironing_grid(params).empty());
}

TEST_CASE("Ironing grid generation rejects invalid parameters", "[Calib][Ironing]")
{
    Calib_Params base;
    base.start = 10;
    base.end = 100;
    base.step = 10;
    base.flow_start = 10;
    base.flow_end = 100;
    base.flow_step = 10;

    SECTION("zero speed step")
    {
        Calib_Params params = base;
        params.step = 0;
        REQUIRE(generate_ironing_grid(params).empty());
    }

    SECTION("speed end below start")
    {
        Calib_Params params = base;
        params.end = params.start - 1;
        REQUIRE(generate_ironing_grid(params).empty());
    }

    SECTION("flow end above coPercent max")
    {
        Calib_Params params = base;
        params.flow_end = 110;
        REQUIRE(generate_ironing_grid(params).empty());
    }

    SECTION("speed start below ironing_speed min")
    {
        Calib_Params params = base;
        params.start = 0.5;
        REQUIRE(generate_ironing_grid(params).empty());
    }
}
