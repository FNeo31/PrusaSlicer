/**
 * Mostly ported from t/gcode.t
 */

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <memory>
#include <regex>
#include <fstream>

#include "libslic3r/GCode.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include "test_data.hpp"

using namespace Slic3r;
using namespace Test;
using namespace Catch;

constexpr bool debug_files = false;

SCENARIO("Origin manipulation", "[GCode]") {
	Slic3r::GCodeGenerator gcodegen;
	WHEN("set_origin to (10,0)") {
    	gcodegen.set_origin(Vec2d(10,0));
    	REQUIRE(gcodegen.origin() == Vec2d(10, 0));
    }
	WHEN("set_origin to (10,0) and translate by (5, 5)") {
		gcodegen.set_origin(Vec2d(10,0));
		gcodegen.set_origin(gcodegen.origin() + Vec2d(5, 5));
		THEN("origin returns reference to point") {
    		REQUIRE(gcodegen.origin() == Vec2d(15,5));
    	}
    }
}


TEST_CASE("Wiping speeds", "[GCode]") {
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
	    { "wipe", "1" },
        { "retract_layer_change", "0" },
    });
    bool have_wipe = false;
    std::vector<double> retract_speeds;
    bool extruded_on_this_layer = false;
    bool wiping_on_new_layer = false;

	GCodeReader parser;
    std::string gcode = Slic3r::Test::slice({TestMesh::cube_20x20x20}, config);
    parser.parse_buffer(gcode, [&] (Slic3r::GCodeReader &self, const Slic3r::GCodeReader::GCodeLine &line) {
        if (line.travel() && line.dist_Z(self) != 0) {
            extruded_on_this_layer = false;
        } else if (line.extruding(self) && line.dist_XY(self) > 0) {
            extruded_on_this_layer = true;
        } else if (line.retracting(self) && line.dist_XY(self) > 0) {
            have_wipe = true;
            wiping_on_new_layer = !extruded_on_this_layer;
            const double f = line.has_f() ? line.f() : self.f();
            double move_time = line.dist_XY(self) / f;
            retract_speeds.emplace_back(std::abs(line.dist_E(self)) / move_time);
        }
    });
    CHECK(have_wipe);
    double expected_retract_speed = config.option<ConfigOptionFloats>("retract_speed")->get_at(0) * 60;
    for (const double retract_speed : retract_speeds) {
        INFO("Wipe moves don\'t retract faster than configured speed");
        CHECK(retract_speed < expected_retract_speed);
    }
    INFO("No wiping after layer change");
    CHECK(!wiping_on_new_layer);
}

bool has_moves_below_z_offset(const DynamicPrintConfig& config) {
	GCodeReader parser;
    std::string gcode = Slic3r::Test::slice({TestMesh::cube_20x20x20}, config);

    unsigned moves_below_z_offset{};
    double configured_offset = config.opt_float("z_offset");
    parser.parse_buffer(gcode, [&] (Slic3r::GCodeReader &self, const Slic3r::GCodeReader::GCodeLine &line) {
        if (line.travel() && line.has_z() && line.z() < configured_offset) {
            moves_below_z_offset++;
        }
    });
    return moves_below_z_offset > 0;
}

TEST_CASE("Z moves with offset", "[GCode]") {
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
	    { "z_offset", 5 },
        { "start_gcode", "" },
    });

    INFO("No lift");
    CHECK(!has_moves_below_z_offset(config));

    config.set_deserialize_strict({{ "retract_lift", "3" }});
    INFO("Lift < z offset");
    CHECK(!has_moves_below_z_offset(config));

    config.set_deserialize_strict({{ "retract_lift", "6" }});
    INFO("Lift > z offset");
    CHECK(!has_moves_below_z_offset(config));
}

std::optional<double> parse_axis(const std::string& line, const std::string& axis) {
    std::smatch matches;
    if (std::regex_search(line, matches, std::regex{axis + "(\\d+)"})) {
        std::string matchedValue = matches[1].str();
        return std::stod(matchedValue);
    }
    return std::nullopt;
}

/**
* This tests the following behavior:
* - complete objects does not crash
* - no hard-coded "E" are generated
* - Z moves are correctly generated for both objects
* - no travel moves go outside skirt
* - temperatures are set correctly
*/
TEST_CASE("Extrusion, travels, temperatures", "[GCode]") {
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "gcode_comments", 1 },
        { "complete_objects", 1 },
        { "extrusion_axis", "A" },
        { "start_gcode", "" },  // prevent any default extra Z move
        { "layer_height", 0.4 },
        { "first_layer_height", 0.4 },
        { "temperature", "200" },
        { "first_layer_temperature", "210" },
        { "retract_length", "0" }
    });

    std::vector<double> z_moves;
    Points travel_moves;
    Points extrusions;
    std::vector<double> temps;

	GCodeReader parser;

    Print print;
    Model model;
    Test::init_print({TestMesh::cube_20x20x20}, print, model, config, false, 2);
    std::string gcode = Test::gcode(print);

    if constexpr (debug_files) {
        std::ofstream gcode_file{"sequential_print.gcode"};
        gcode_file << gcode;
    }

    parser.parse_buffer(gcode, [&] (Slic3r::GCodeReader &self, const Slic3r::GCodeReader::GCodeLine &line) {
        INFO("Unexpected E argument");
        CHECK(!line.has_e());

        if (line.has_z() && std::abs(line.dist_Z(self)) > 0) {
            z_moves.emplace_back(line.z());
        }
        if (line.has_x() || line.has_y()) {
            if (line.extruding(self) || line.has_unknown_axis()) {
                extrusions.emplace_back(scaled(line.x()), scaled(line.y()));
            } else if (!extrusions.empty()){ // skip initial travel move to first skirt point
                travel_moves.emplace_back(scaled(line.x()), scaled(line.y()));
            }
        } else if (line.cmd_is("M104") || line.cmd_is("M109")) {
            const std::optional<double> parsed_temperature = parse_axis(line.raw(), "S");
            if (!parsed_temperature) {
                FAIL("Failed to parse temperature!");
            }
            if (temps.empty() || temps.back() != parsed_temperature) {
                temps.emplace_back(*parsed_temperature);
            }
        }
    });

    // Remove last travel_moves returning to origin
    if (travel_moves.back().x() == 0 && travel_moves.back().y() == 0) {
        travel_moves.pop_back();
    }

    const unsigned layer_count = 20 / 0.4;
    INFO("Complete_objects generates the correct number of Z moves.");
    CHECK(z_moves.size() == layer_count * 2);
    auto first_moves = tcb::span{z_moves}.subspan(0, layer_count);
    auto second_moves = tcb::span{z_moves}.subspan(layer_count);

    CHECK( std::vector(first_moves.begin(), first_moves.end()) == std::vector(second_moves.begin(), second_moves.end()));
    const Polygon convex_hull{Geometry::convex_hull(extrusions)};
    INFO("All travel moves happen within skirt.");
    for (const Point& travel_move : travel_moves) {
        CHECK(convex_hull.contains(travel_move));
    }
    INFO("Expected temperature changes");
    CHECK(temps == std::vector<double>{210, 200, 210, 200, 0});
}


TEST_CASE("Used filament", "[GCode]") {
    DynamicPrintConfig config1 = Slic3r::DynamicPrintConfig::full_print_config();
    config1.set_deserialize_strict({
        { "retract_length", "0" },
        { "use_relative_e_distances", 1 },
        { "layer_gcode", "G92 E0\n" },
    });
    Print print1;
    Model model1;
    Test::init_print({TestMesh::cube_20x20x20}, print1, model1, config1);
    Test::gcode(print1);

    DynamicPrintConfig config2 = Slic3r::DynamicPrintConfig::full_print_config();
    config2.set_deserialize_strict({
        { "retract_length", "999" },
        { "use_relative_e_distances", 1 },
        { "layer_gcode", "G92 E0\n" },
    });
    Print print2;
    Model model2;
    Test::init_print({TestMesh::cube_20x20x20}, print2, model2, config2);
    Test::gcode(print2);

    INFO("Final retraction is not considered in total used filament");
    CHECK(print1.print_statistics().total_used_filament == print2.print_statistics().total_used_filament);
}

void check_m73s(Print& print){
    std::vector<double> percent{};
    bool got_100 = false;
    bool extruding_after_100 = 0;

	GCodeReader parser;
    std::string gcode = Slic3r::Test::gcode(print);
    parser.parse_buffer(gcode, [&] (Slic3r::GCodeReader &self, const Slic3r::GCodeReader::GCodeLine &line) {

        if (line.cmd_is("M73")) {
            std::optional<double> p = parse_axis(line.raw(), "P");
            if (!p) {
                FAIL("Failed to parse percent");
            }
            percent.emplace_back(*p);
            got_100 = p == Approx(100);
        }
        if (line.extruding(self) && got_100) {
            extruding_after_100 = true;
        }
    });
    INFO("M73 is never given more than 100%");
    for (const double value : percent) {
        CHECK(value <= 100);
    }
    INFO("No extrusions after M73 P100.");
    CHECK(!extruding_after_100);
}


TEST_CASE("M73s have correct percent values", "[GCode]") {
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();

    SECTION("Single object") {
        config.set_deserialize_strict({
            {" gcode_flavor", "sailfish" },
            {" raft_layers", 3 },
        });

        Print print;
        Model model;
        Test::init_print({TestMesh::cube_20x20x20}, print, model, config);
        check_m73s(print);
    }

    SECTION("Two copies of single object") {
        config.set_deserialize_strict({
            {" gcode_flavor", "sailfish" },
        });
        Print print;
        Model model;

        Test::init_print({TestMesh::cube_20x20x20}, print, model, config, false, 2);
        check_m73s(print);

        if constexpr (debug_files) {
            std::ofstream gcode_file{"M73_2_copies.gcode"};
            gcode_file << Test::gcode(print);
        }
    }

    SECTION("Two objects") {
        config.set_deserialize_strict({
            {" gcode_flavor", "sailfish" },
        });
        Print print;
        Model model;
        Test::init_print({TestMesh::cube_20x20x20, TestMesh::cube_20x20x20}, print, model, config);
        check_m73s(print);
    }

    SECTION("One layer object") {
        config.set_deserialize_strict({
            {" gcode_flavor", "sailfish" },
        });
        Print print;
        Model model;
        TriangleMesh test_mesh{mesh(TestMesh::cube_20x20x20)};
        const auto layer_height = static_cast<float>(config.opt_float("layer_height"));
        test_mesh.scale(Vec3f{1.0F, 1.0F, layer_height/20.0F});
        Test::init_print({test_mesh}, print, model, config);
        check_m73s(print);

        if constexpr (debug_files) {
            std::ofstream gcode_file{"M73_one_layer.gcode"};
            gcode_file << Test::gcode(print);
        }
    }
}


TEST_CASE("M201 for acceleation reset", "[GCode]") {
    DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
	    { "gcode_flavor", "repetier" },
        { "default_acceleration", 1337 },
    });

	GCodeReader parser;
    std::string gcode = Slic3r::Test::slice({TestMesh::cube_with_hole}, config);

    bool has_accel = false;
    bool has_m204 = false;

    parser.parse_buffer(gcode, [&] (Slic3r::GCodeReader &self, const Slic3r::GCodeReader::GCodeLine &line) {
        if (line.cmd_is("M201") && line.has_x() && line.has_y()) {
            if (line.x() == 1337 && line.y() == 1337) {
                has_accel = true;
            }
        }
        if (line.cmd_is("M204") && line.raw().find('S') != std::string::npos) {
            has_m204 = true;
        }
    });

    INFO("M201 is generated for repetier firmware.");
    CHECK(has_accel);
    INFO("M204 is not generated for repetier firmware");
    CHECK(!has_m204);
}

#include "libslic3r/GCode/NonPlanarInventory.hpp"
TEST_CASE("Native nonplanar top uses actual source mesh and preserves unsupported output", "[GCode][NonPlanar]")
{
    using namespace Slic3r::GCode::NonPlanar;
    // Closed shallow ramp, deliberately less than one slicing layer of relief.
    std::vector<Vec3f> vertices = {{0,0,0},{20,0,0},{20,20,0},{0,20,0},
                                 {0,0,4.10f},{20,0,4.16f},{20,20,4.16f},{0,20,4.10f}};
    std::vector<Vec3i> faces = {{0,2,1},{0,3,2},{4,5,6},{4,6,7},
        {0,1,5},{0,5,4},{1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7}};
    TriangleMesh ramp(vertices,faces);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"layer_height","0.2"},{"first_layer_height","0.2"},
        {"perimeters","2"},{"fill_density","100%"},{"top_solid_layers","3"},
        {"bottom_solid_layers","3"},{"skirts","0"},{"brim_width","0"},
        {"arc_fitting","disabled"},{"scarf_seam_placement","nowhere"},
        {"ironing","0"},{"support_material","0"},{"raft_layers","0"},
        {"complete_objects","0"},{"z_offset","0"},{"before_layer_gcode",""},
        {"layer_gcode",""},{"start_gcode",""},{"end_gcode",""},{"binary_gcode","0"},
        {"nonplanar_top_enabled","1"}});
    // Deliberately small test envelope. Not a real printhead specification.
    const HeadEnvelope test_head{.4,.15,{{{-.18,-.18,0},{.18,.18,.05}},
        {{-.15,-.15,.10},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}}};
    REQUIRE(valid_head(test_head));
    config.set_key_value("nonplanar_head_envelope",new ConfigOptionString(serialize_head(test_head)));
    const std::string enabled=Test::slice({ramp},config);
    REQUIRE(enabled.find("; NONPLANAR_TOP ready")!=std::string::npos);
    // End-to-end test: inspect actual G-code, not synthetic planner output.
    REQUIRE(enabled.find("; NONPLANAR_TOP path\n")!=std::string::npos);
    bool xyz_extrusion=false;
    GCodeReader reader;
    reader.parse_buffer(enabled,[&](GCodeReader &self,const GCodeReader::GCodeLine &line){
        if(line.extruding(self)&&line.dist_XY(self)>0&&std::abs(line.dist_Z(self))>0.0001)xyz_extrusion=true;
    });
    REQUIRE(xyz_extrusion);
    config.set_key_value("nonplanar_head_envelope",new ConfigOptionString(""));
    const auto fallback=Test::slice({ramp},config);
    REQUIRE(fallback.find("; NONPLANAR_TOP planar fallback")!=std::string::npos);
    REQUIRE(fallback.find("; NONPLANAR_TOP path\n")==std::string::npos);
    config.set_key_value("nonplanar_top_enabled",new ConfigOptionBool(false));
    const auto disabled=Test::slice({ramp},config);
    REQUIRE(disabled.find("; NONPLANAR_TOP")==std::string::npos);
    auto commands=[](const std::string &gcode){
        std::string out,line;
        std::istringstream input(gcode);
        while(std::getline(input,line)){
            auto end=line.find(';');
            line=line.substr(0,end);
            if(line.find_first_not_of(" \t\r")!=std::string::npos)out+=line+'\n';
        }
        return out;
    };
    REQUIRE(commands(fallback)==commands(disabled));
}

#include "libslic3r/GCode/NonPlanarCurvedNative.hpp"
TEST_CASE("True curved cap stages actual pre-perimeter slices without committing unsupported export", "[GCode][NonPlanar][CurvedCap]")
{
    using namespace Slic3r::GCode::NonPlanar;
    std::vector<Vec3f> vertices={{0,0,0},{20,0,0},{20,20,0},{0,20,0},
        {0,0,4.4f},{20,0,4.7f},{20,20,4.7f},{0,20,4.4f}};
    std::vector<Vec3i> faces={{0,2,1},{0,3,2},{4,5,6},{4,6,7},
        {0,1,5},{0,5,4},{1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7}};
    TriangleMesh ramp(vertices,faces);
    DynamicPrintConfig c=DynamicPrintConfig::full_print_config();
    c.set_deserialize_strict({{"layer_height","0.2"},{"first_layer_height","0.2"},{"skirts","0"},{"brim_width","0"},
        {"arc_fitting","disabled"},{"scarf_seam_placement","nowhere"},{"ironing","0"},{"support_material","0"},
        {"raft_layers","0"},{"complete_objects","0"},{"wipe_tower","0"},{"z_offset","0"},
        {"start_gcode",""},{"before_layer_gcode",""},{"layer_gcode",""},{"end_gcode",""},
        {"fill_density","100%"},{"top_solid_layers","6"},
        {"nonplanar_curved_layers_enabled","0"},{"nonplanar_curved_shells","3"}});
    const HeadEnvelope test_head{.4,.15,{{{-.18,-.18,0},{.18,.18,.05}},{{-.15,-.15,.10},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}}};
    c.set_key_value("nonplanar_head_envelope",new ConfigOptionString(serialize_head(test_head)));
    Print print; Model model;
    Test::init_print({ramp},print,model,c);
    auto *object=const_cast<PrintObject*>(print.objects().front());
    object->slice(); // same actual pre-perimeter stage as production
    std::string reason;
    auto transaction=prepare_curved_transaction(*object,reason);
    INFO(reason);
    REQUIRE(transaction.has_value());
    REQUIRE(transaction->proposal.shells.size()==3);
    REQUIRE(transaction->proposal.roof_max-transaction->proposal.roof_min>.2);
    REQUIRE_FALSE(transaction->cuts.empty());
    for(auto &cut:transaction->cuts){
        REQUIRE(cut.layer>transaction->proposal.floor_layer);
        REQUIRE(cut.replacement.surfaces.empty());
        REQUIRE(cut.original.surfaces.size()==object->get_layer(int(cut.layer))->get_region(0)->slices().surfaces.size());
    }
    REQUIRE_FALSE(transaction->export_ready());
    c.set_key_value("nonplanar_curved_layers_enabled",new ConfigOptionBool(true));
    // Production is still gated. Exercise actual planar floor inventory and
    // native writer in a non-publishing dry-run; unsupported floors must not
    // create output. A later linked regression will verify certificate success.
    try { (void)Test::slice({ramp},c); FAIL("Development dry-run must not export printable G-code"); }
    catch(const std::exception &e){INFO(e.what());REQUIRE(std::string(e.what()).find("Curved")!=std::string::npos);}
}

TEST_CASE("Fuzzy Z is independent of normal Fuzzy Skin and uses native top G-code", "[GCode][NonPlanar][ZFuzzy]")
{
    using namespace Slic3r::GCode::NonPlanar;
    DynamicPrintConfig c=DynamicPrintConfig::full_print_config();
    c.set_deserialize_strict({{"layer_height","0.2"},{"first_layer_height","0.2"},{"perimeters","2"},
        {"fill_density","100%"},{"top_solid_layers","3"},{"bottom_solid_layers","3"},
        {"skirts","0"},{"brim_width","0"},{"arc_fitting","disabled"},{"scarf_seam_placement","nowhere"},
        {"ironing","0"},{"support_material","0"},{"raft_layers","0"},{"complete_objects","0"},{"wipe_tower","0"},
        {"z_offset","0"},{"before_layer_gcode",""},{"layer_gcode",""},{"start_gcode",""},{"end_gcode",""},
        {"binary_gcode","0"},{"nonplanar_top_enabled","0"},{"nonplanar_curved_layers_enabled","0"},
        {"nonplanar_z_fuzzy_enabled","1"},{"nonplanar_z_fuzzy_inherit","1"},
        {"fuzzy_skin_point_dist","0.8"},{"fuzzy_skin_thickness","0.06"}});
    const HeadEnvelope test_head{.4,.15,{{{-.18,-.18,0},{.18,.18,.05}},{{-.15,-.15,.10},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}}};
    c.set_key_value("nonplanar_head_envelope",new ConfigOptionString(serialize_head(test_head)));
    const auto gcode=Test::slice({TestMesh::cube_20x20x20},c);
    REQUIRE(gcode.find("; NONPLANAR_TOP ready")!=std::string::npos);
    REQUIRE(gcode.find("; NONPLANAR_TOP path\n")!=std::string::npos);
    bool xyz_extrusion=false;
    GCodeReader reader;
    reader.parse_buffer(gcode,[&](GCodeReader &self,const GCodeReader::GCodeLine &line){
        if(line.extruding(self)&&line.dist_XY(self)>0&&std::abs(line.dist_Z(self))>0.0001)xyz_extrusion=true;
    });
    REQUIRE(xyz_extrusion);
    c.set_key_value("nonplanar_z_fuzzy_enabled",new ConfigOptionBool(false));
    REQUIRE(Test::slice({TestMesh::cube_20x20x20},c).find("; NONPLANAR_TOP path\n")==std::string::npos);
}

#include "libslic3r/GCode/NonPlanarCurvedWriter.hpp"
TEST_CASE("Curved cap emits native XYZ and E only after complete motion certification", "[GCode][NonPlanar][CurvedEmitter]")
{
    using namespace Slic3r::GCode::NonPlanar;
    auto roof=[](XY p)->std::optional<double>{return 4.4+.015*p.x;};
    const auto p=propose_cap({0,0,20,20},4.,CapOptions{},roof);
    REQUIRE(p.state==CurvedCapProposal::State::geometry_only);
    const HeadEnvelope test_head{.4,.15,{{{-.02,-.02,0},{.02,.02,.025}},{{-.15,-.15,.2},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}}};
    Beads floor;
    for(int j=0;j<=100;++j)REQUIRE(floor.add({{0,.2*j,4.},{20,.2*j,4.},.42,3.8}));
    const CurvedMotionLimits limits{{-1,-1,22,22},10,20,2,2,.6,.06,.3,.25,.02};
    const auto plan=certify_curved_motions(p,test_head,floor,{0,0,4.},limits,roof);
    INFO(plan.reason);
    REQUIRE(plan.certified);
    Print print;Model model;
    auto config=DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"use_relative_e_distances","0"}});
    Test::init_print({TestMesh::cube_20x20x20},print,model,config);
    GCodeWriter writer;writer.apply_print_config(print.config());writer.set_extruders({0});writer.set_extruder(0);
    writer.update_position(Vec3d(0,0,4));
    auto invalid=plan;invalid.certified=false;
    REQUIRE_FALSE(emit_certified_shells(writer,invalid).has_value());
    REQUIRE(writer.get_position().z()==4.);
    const auto output=emit_certified_shells(writer,plan);
    REQUIRE(output.has_value());
    REQUIRE(output->find("; NONPLANAR_CURVED_SHELL 3")!=std::string::npos);
    bool xyz_extrusion=false;double extrusion=0;
    GCodeReader reader;
    reader.parse_buffer(std::string("M82\nG92 E0\n")+*output,[&](GCodeReader &self,const GCodeReader::GCodeLine &line){
        if(line.extruding(self)&&line.dist_XY(self)>0){extrusion+=line.dist_E(self);if(std::abs(line.dist_Z(self))>0.0001)xyz_extrusion=true;}
    });
    REQUIRE(xyz_extrusion);
    REQUIRE(extrusion==Catch::Approx(plan.total_volume*writer.extruder()->e_per_mm3()).epsilon(.01));
}
