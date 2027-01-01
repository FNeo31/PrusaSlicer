#include "../PrusaSlicer.hpp"
#include "CLI.hpp"
#include "libslic3r/GCode/NonPlanarHeadImport.hpp"
#include <boost/nowide/iostream.hpp>
#include <iomanip>
#include <locale>

namespace Slic3r::CLI {

static int check_nonplanar_head(const Data &cli)
{
    using namespace Slic3r::GCode::NonPlanar;
    try {
        if(cli.actions_config.keys().size()!=1||!cli.input_files.empty())
            throw std::runtime_error("Use --check-nonplanar-head FILE by itself; no print action is performed.");
        const auto path=cli.actions_config.opt_string("check_nonplanar_head");
        if(path.empty())throw std::runtime_error("Head filename required.");
        double diameter=.4;
        if(cli.overrides_config.has("nozzle_diameter")){
            const auto &v=cli.overrides_config.option<ConfigOptionFloats>("nozzle_diameter")->values;
            if(v.size()!=1)throw std::runtime_error("Provide one nozzle diameter for this diagnostic.");
            diameter=v.front();
        }
        auto h=import_head_mesh(path); // exact method used by head setup dialog
        auto profile=head_from_mesh(h.triangles,{0,0,0},diameter,.15,h.mesh_padding);
        if(!profile)throw std::runtime_error("No valid complete-head envelope at tip (0,0,0); check orientation and units.");
        auto bbox=h.mesh.bounding_box();
        Box envelope=profile->bands.front();for(auto& b:profile->bands){
            envelope.lo.x=std::min(envelope.lo.x,b.lo.x);envelope.lo.y=std::min(envelope.lo.y,b.lo.y);envelope.lo.z=std::min(envelope.lo.z,b.lo.z);
            envelope.hi.x=std::max(envelope.hi.x,b.hi.x);envelope.hi.y=std::max(envelope.hi.y,b.hi.y);envelope.hi.z=std::max(envelope.hi.z,b.hi.z);
        }
        std::ostringstream json;json.imbue(std::locale::classic());json<<std::setprecision(12);
        // A geometry check does not confirm the real physical assembly.
        json<<"{\"valid\":true,\"physical_confirmed\":false,\"units\":\"mm\",\"tip\":[0,0,0],\"step\":"<<(h.is_step?"true":"false")
            <<",\"triangles\":"<<h.triangles.size()<<",\"bands\":"<<profile->bands.size()<<",\"mesh_padding\":"<<h.mesh_padding
            <<",\"profile_format\":\"NP3\",\"directional_axes\":"<<footprint_axes<<",\"directional_bands\":"<<profile->footprints.size()
            <<",\"nozzle_diameter\":"<<diameter<<",\"extra_clearance\":0.15,\"source_min\":["<<bbox.min.x()<<","<<bbox.min.y()<<","<<bbox.min.z()
            <<"],\"source_max\":["<<bbox.max.x()<<","<<bbox.max.y()<<","<<bbox.max.z()<<"],\"envelope_min\":["<<envelope.lo.x<<","<<envelope.lo.y<<","<<envelope.lo.z
            <<"],\"envelope_max\":["<<envelope.hi.x<<","<<envelope.hi.y<<","<<envelope.hi.z<<"]}";
        boost::nowide::cout<<json.str()<<std::endl;
        return 0;
    } catch(const std::exception &e){boost::nowide::cerr<<"Head geometry rejected: "<<e.what()<<std::endl;return 1;}
}

int run(int argc, char** argv)
{
    Data cli;
    if (!setup(cli, argc, argv))
        return 1;

    if(cli.actions_config.has("check_nonplanar_head"))
        return check_nonplanar_head(cli);

    if (process_profiles_sharing(cli))
        return 1;

    bool                start_gui          = cli.empty() || (cli.actions_config.empty() && !cli.transform_config.has("cut"));
    PrinterTechnology   printer_technology = get_printer_technology(cli.overrides_config);
    DynamicPrintConfig  print_config       = {};
    std::vector<Model>  models;

#ifdef SLIC3R_GUI
    GUI::GUI_InitParams gui_params;
    start_gui |= init_gui_params(gui_params, argc, argv, cli);

    if (gui_params.start_as_gcodeviewer)
        return start_as_gcode_viewer(gui_params);
#endif

    if (!load_print_data(models, print_config, printer_technology, cli))
        return 1;

    if (!start_gui && is_needed_post_processing(print_config))
        return 0;

    if (!process_transform(cli, print_config, models))
        return 1;

    if (!process_actions(cli, print_config, models))
        return 1;

    if (start_gui) {
#ifdef SLIC3R_GUI
        return start_gui_with_params(gui_params);
#else
        // No GUI support. Just print out a help.
        print_help(false);
        // If started without a parameter, consider it to be OK, otherwise report an error code (no action etc).
        return (argc == 0) ? 0 : 1;
#endif
    }

    return 0;
}

}