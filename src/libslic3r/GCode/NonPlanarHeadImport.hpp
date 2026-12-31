#ifndef slic3r_GCode_NonPlanarHeadImport_hpp_
#define slic3r_GCode_NonPlanarHeadImport_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarInventory.hpp"
#include "../FileReader.hpp"
#include "../Model.hpp"
#include "../TriangleMesh.hpp"
#include <boost/algorithm/string/predicate.hpp>
#include <stdexcept>

namespace Slic3r { namespace GCode { namespace NonPlanar {
inline constexpr double head_step_chord_error=.005; // mm absolute OCCT deflection
inline constexpr double head_step_angular_error=.08726646259971647; // 5 degrees in radians
inline constexpr double head_step_mesh_padding=.02; // mesh + numerical uncertainty; user clearance additional
struct ImportedHead {
    TriangleMesh mesh;
    std::vector<Triangle> triangles;
    bool is_step=false;
    double mesh_padding=0.;
};
// Same native import path used by the head setup dialog and linked slicer tests.
// STL/STEP normals are in original file coordinates; STEP solid placements are
// retained by OCCT. Do not use the plater's centering/bed-placement heuristics.
inline ImportedHead import_head_mesh(const std::string &path) {
    const bool is_step=boost::algorithm::iends_with(path,".step")||boost::algorithm::iends_with(path,".stp");
    if(!is_step&&!boost::algorithm::iends_with(path,".stl"))
        throw std::runtime_error("Formato esperado: STL, STEP ou STP.");
    Model model=FileReader::load_model(path,FileReader::LoadAttribute::AddDefaultInstances,nullptr,
        is_step?std::make_optional(std::make_pair(head_step_chord_error,head_step_angular_error)):std::nullopt);
    ImportedHead out;out.is_step=is_step;out.mesh_padding=is_step?head_step_mesh_padding:0.;
    for(const auto *object:model.objects)out.mesh.merge(object->raw_mesh());
    if(out.mesh.empty())throw std::runtime_error("O modelo não contém geometria.");
    for(const auto &v:out.mesh.its.vertices)if(!v.allFinite()||v.cwiseAbs().maxCoeff()>100000.f)
        throw std::runtime_error("Coordenadas inválidas ou fora dos limites.");
    const auto bounds=out.mesh.bounding_box();const Vec3d dims=bounds.max-bounds.min;
    if((dims.array()<=0.).any())throw std::runtime_error("O modelo não tem dimensão nas três direções.");
    if(out.mesh.its.indices.size()>400000)
        throw std::runtime_error("Modelo acima de 400000 triângulos. Simplifica a geometria sem remover a proteção da cabeça.");
    // Never accept visibly incomplete CAD tessellation as a verified assembly.
    if(is_step&&its_num_open_edges(out.mesh.its)!=0)
        throw std::runtime_error("A triangulação STEP contém faces abertas/incompletas. Não pode confirmar a cabeça de colisão.");
    out.triangles.reserve(out.mesh.its.indices.size());
    for(const auto &ix:out.mesh.its.indices){Triangle triangle;
        for(size_t j=0;j<3;++j){if(ix[j]<0||size_t(ix[j])>=out.mesh.its.vertices.size())throw std::runtime_error("Índices inválidos.");
            const auto &v=out.mesh.its.vertices[ix[j]];triangle[j]={v.x(),v.y(),v.z()};}
        out.triangles.push_back(triangle);
    }
    return out;
}
}}}
#endif
