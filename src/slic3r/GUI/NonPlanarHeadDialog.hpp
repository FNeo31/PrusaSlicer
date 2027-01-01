#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/checkbox.h>
#include <wx/dcbuffer.h>
#include <wx/dialog.h>
#include <wx/filedlg.h>
#include <wx/filename.h>
#include <wx/stdpaths.h>
#include <wx/panel.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/utils.h>

#include "GUI_App.hpp"
#include "libslic3r/AppConfig.hpp"
#include "libslic3r/FileReader.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/GCode/NonPlanarInventory.hpp"
#include "libslic3r/GCode/NonPlanarHeadImport.hpp"

namespace Slic3r::GUI {

class NonPlanarHeadDialog final : public wxDialog {
    AppConfig &m_config;
    std::string m_section;
    wxChoice *m_type = nullptr;
    std::array<wxTextCtrl *, 6> m_fields{};
    wxStaticText *m_info = nullptr;
    wxPanel *m_preview = nullptr;
    wxString m_path;
    std::vector<std::array<Vec3d, 3>> m_preview_triangles;
    std::vector<GCode::NonPlanar::Triangle> m_full_triangles;
    wxCheckBox *m_confirm = nullptr;
    std::string m_saved_envelope;
    Vec3d m_min = Vec3d::Zero(), m_max = Vec3d::Zero();
    double m_mesh_padding = 0.;
    bool m_is_step = false;
    std::vector<GCode::NonPlanar::Box> m_preview_bands;


    static wxString t(const char *text) { return wxString::FromUTF8(text); }

    static std::string section_for(const std::string &printer)
    {
        const char digits[] = "0123456789abcdef";
        std::string section = "nonplanar_head_";
        for (const unsigned char c : printer) {
            section += digits[c >> 4];
            section += digits[c & 15];
        }
        return section;
    }

    bool number(size_t index, double &out) const
    {
        wxString value = m_fields[index]->GetValue();
        value.Trim(true).Trim(false);
        if (value.empty()) return false;
        // Handle both decimal separators, independently of the wx locale.
        value.Replace(",", ".");
        unsigned separators = 0, digit_count = 0;
        for (size_t i = 0; i < value.size(); ++i) {
            const wxUniChar c = value[i];
            if (c >= '0' && c <= '9') ++digit_count;
            else if (c == '.' && ++separators == 1) {}
            else if ((c == '+' || c == '-') && i == 0) {}
            else return false;
        }
        return digit_count > 0 && value.ToCDouble(&out) && std::isfinite(out);
    }

    bool tip(Vec3d &out) const
    {
        for (size_t axis = 0; axis < 3; ++axis) {
            double v = 0;
            if (!number(axis + 2, v) || std::abs(v) > 10000.) return false;
            out[axis] = v;
        }
        return true;
    }

    void update_head_info()
    {
        m_preview_bands.clear();
        if(m_full_triangles.empty()){m_info->SetLabel(t("Sem modelo da cabeça."));return;}
        const Vec3d dims=m_max-m_min;Vec3d nozzle;
        if(!tip(nozzle)){m_info->SetLabel(t("Coordenadas da ponta inválidas."));return;}
        const Vec3d lower=m_min-nozzle,upper=m_max-nozzle;
        const bool z_ok=lower.z()>=-1e-6&&lower.z()<=std::max(1e-5,m_mesh_padding)&&upper.z()>1.;
        m_info->SetLabel(wxString::Format("%s: %.2f x %.2f x %.2f mm | %zu triângulos\n"
            "X [%.3f; %.3f] Y [%.3f; %.3f] Z [%.3f; %.3f] mm relativos à ponta\n"
            "Margem de triangulação: %.3f mm | +Z: %s",m_is_step?t("STEP"):t("STL"),dims.x(),dims.y(),dims.z(),
            m_full_triangles.size(),lower.x(),upper.x(),lower.y(),upper.y(),lower.z(),upper.z(),m_mesh_padding,
            z_ok?t("compatível (confirma montagem)"):t("inválido — verifica a ponta")));
    }

    void paint()
    {
        wxAutoBufferedPaintDC dc(m_preview);
        dc.SetBackground(wxBrush(m_preview->GetBackgroundColour()));
        dc.Clear();
        dc.SetTextForeground(m_preview->GetForegroundColour());
        const wxSize size = m_preview->GetClientSize();
        Vec3d nozzle = Vec3d::Zero();
        const bool tip_ok = tip(nozzle);
        for (int view = 0; view != 3; ++view) {
            const int u = view==2 ? 1 : 0, v = view==0 ? 1 : 2;
            const int left = view * (size.x / 3);
            dc.DrawText(view == 0 ? "XY" : view==1 ? "XZ" : "YZ", left + 10, 5);
            if (m_preview_triangles.empty()) continue;
            const double x0 = tip_ok ? std::min(m_min[u], nozzle[u]) : m_min[u];
            const double x1 = tip_ok ? std::max(m_max[u], nozzle[u]) : m_max[u];
            const double y0 = tip_ok ? std::min(m_min[v], nozzle[v]) : m_min[v];
            const double y1 = tip_ok ? std::max(m_max[v], nozzle[v]) : m_max[v];
            const double scale = std::min(std::max(2, size.x / 3 - 25) / std::max(0.1, x1 - x0),
                                          std::max(2, size.y - 56) / std::max(0.1, y1 - y0));
            const auto project = [&](const Vec3d &p) {
                return wxPoint(left + size.x / 6 + int((p[u] - (x0 + x1) / 2) * scale),
                               size.y / 2 + 8 - int((p[v] - (y0 + y1) / 2) * scale));
            };
            dc.SetPen(wxPen(wxColour(87, 136, 158)));
            for (const auto &tri : m_preview_triangles) {
                const wxPoint p[] = {project(tri[0]), project(tri[1]), project(tri[2]), project(tri[0])};
                dc.DrawLines(4, p);
            }
            if(tip_ok&&!m_preview_bands.empty()){
                dc.SetPen(wxPen(wxColour(58,145,78),1));dc.SetBrush(*wxTRANSPARENT_BRUSH);
                for(const auto &band:m_preview_bands){
                    if(view==0)continue; // elevation shows all Z bands clearly
                    const Vec3d lo=Vec3d(band.lo.x,band.lo.y,band.lo.z)+nozzle,hi=Vec3d(band.hi.x,band.hi.y,band.hi.z)+nozzle;
                    auto a=project(lo),b=project(hi);
                    dc.DrawRectangle(std::min(a.x,b.x),std::min(a.y,b.y),std::max(1,std::abs(a.x-b.x)),std::max(1,std::abs(a.y-b.y)));
                }
            }
            if (tip_ok) {
                const auto p = project(nozzle);
                dc.SetPen(wxPen(wxColour(228, 90, 31), 2));
                dc.DrawLine(p.x - 7, p.y, p.x + 8, p.y);
                dc.DrawLine(p.x, p.y - 7, p.x, p.y + 8);
            }
        }
        if (m_preview_triangles.empty())
            dc.DrawText(t("Importa um STL ou STEP para ver a geometria."), 10, 40);
    }

    void load_head(const wxString &path, bool fresh=false)
    {
        const wxString ext = path.AfterLast('.').Lower();
        if (ext != "stl" && ext != "step" && ext != "stp")
            throw std::runtime_error("Formato esperado: STL, STEP ou STP.");
        wxBusyCursor busy;
        auto imported=GCode::NonPlanar::import_head_mesh(into_u8(path));
        const TriangleMesh &mesh=imported.mesh;
        const auto bounds=mesh.bounding_box();
        const size_t count=mesh.its.indices.size();
        std::vector<std::array<Vec3d,3>> preview;
        m_full_triangles.swap(imported.triangles);
        if(m_confirm)m_confirm->SetValue(false);
        const size_t stride = std::max<size_t>(1, (count + 2499) / 2500);
        for (size_t i = 0; i < count; i += stride) {
            const auto &ix = mesh.its.indices[i];
            preview.push_back({mesh.its.vertices[ix[0]].cast<double>(),
                               mesh.its.vertices[ix[1]].cast<double>(),
                               mesh.its.vertices[ix[2]].cast<double>()});
        }
        m_preview_triangles.swap(preview);
        m_min = bounds.min;
        m_max = bounds.max;
        m_path = path;m_is_step=imported.is_step;m_mesh_padding=imported.mesh_padding;
        // New source geometry is expected to have the nozzle tip at (0,0,0).
        // This is a reference field, not a transform of the CAD model.
        if(fresh)for(size_t axis=2;axis<=4;++axis)m_fields[axis]->ChangeValue("0");
        update_head_info();
        m_preview->Refresh();
    }

    static wxString local_ender_head()
    {
        wxFileName exe(wxStandardPaths::Get().GetExecutablePath());
        wxFileName mesh(exe.GetPath(), t("Ender_FN_Head_Simplificada.stl"));
        mesh.AppendDir(t("heads"));
        return mesh.GetFullPath();
    }

    void use_local_ender_head()
    {
        const wxString path = local_ender_head();
        if (!wxFileName::FileExists(path)) {
            wxMessageBox(t("O ficheiro privado da cabeça não está na pasta heads junto ao executável.\n"
                           "Seleciona o STL simplificado Ender_FN_Head_Simplificada.stl (ou o STEP original)."),
                         t("Cabeça Ender simplificada"), wxOK | wxICON_INFORMATION, this);
            browse();
            return;
        }
        try {
            load_head(path, true); // Same importer, same validation, confirmation stays unchecked.
        } catch (const std::exception &e) {
            wxMessageBox(t("O modelo não foi importado.\n") + from_u8(e.what()), t("Importação da cabeça"), wxOK | wxICON_ERROR, this);
        }
    }

    void browse()
    {
        wxFileDialog picker(this, t("Importar modelo da cabeça"), "", "",
                            "STL (*.stl)|*.stl|STEP (*.step;*.stp)|*.step;*.stp|STL / STEP|*.stl;*.step;*.stp",
                            wxFD_OPEN | wxFD_FILE_MUST_EXIST);
        picker.SetFilterIndex(2);
        if (picker.ShowModal() != wxID_OK) return;
        try {
            load_head(picker.GetPath(),true);
        } catch (const std::exception &e) {
            wxMessageBox(t("O modelo não foi importado.\n") + from_u8(e.what()), t("Importação da cabeça"), wxOK | wxICON_ERROR, this);
        }
    }

    void verify_envelope()
    {
        double dia=0,clearance=0;Vec3d nozzle;
        if(!number(0,dia)||!number(5,clearance)||!tip(nozzle)||clearance<.1||m_full_triangles.empty()){
            wxMessageBox(t("Importa a geometria e verifica a ponta, o diâmetro e a folga."),t("Envolvente"),wxOK|wxICON_WARNING,this);return;
        }
        auto envelope=GCode::NonPlanar::head_from_mesh(m_full_triangles,{nozzle.x(),nozzle.y(),nozzle.z()},dia,clearance,m_mesh_padding);
        if(!envelope){wxMessageBox(t("A envolvente não foi validada. A ponta tem de estar no ponto mais baixo do modelo e +Z para cima."),t("Envolvente"),wxOK|wxICON_WARNING,this);return;}
        m_preview_bands=envelope->bands;
        m_info->SetLabel(m_info->GetLabel()+wxString::Format("\nEnvolvente: %zu bandas; folga adicional %.3f mm",m_preview_bands.size(),clearance) +
            t("\nRetângulos verdes: limites externos. Cálculo usa perfis direcionais da geometria."));
        m_preview->Refresh();
    }

    void save()
    {
        double dia = 0, exposed = 0, clearance = 0;
        Vec3d nozzle = Vec3d::Zero();
        if (!number(0, dia) || dia < 0.1 || dia > 3. ||
            !number(1, exposed) || exposed <= 0. || exposed > 100. ||
            !tip(nozzle) || !number(5, clearance) || clearance < 0.1 || clearance > 20.) {
            wxMessageBox(t("Verifica os valores em mm: diâmetro 0,10 a 3; saliência maior que 0 e até 100; "
                           "ponta entre -10000 e 10000; folga 0,10 a 20."),
                         t("Valores inválidos"), wxOK | wxICON_WARNING, this);
            return;
        }
        m_saved_envelope.clear();
        if(m_confirm && m_confirm->GetValue()){
            auto envelope=GCode::NonPlanar::head_from_mesh(m_full_triangles,
              {nozzle.x(),nozzle.y(),nozzle.z()},dia,clearance,m_mesh_padding);
            if(!envelope){
                wxMessageBox(t("A geometria não permite confirmar a cabeça completa. Verifica a ponta no ponto mais baixo do bico, as unidades e a orientação."),
                  t("Geometria insuficiente"),wxOK|wxICON_WARNING,this);
                return;
            }
            m_saved_envelope=GCode::NonPlanar::serialize_head(*envelope);
            if(m_saved_envelope.empty())return;
        }
        const char *keys[] = {"diameter", "exposed", "tip_x", "tip_y", "tip_z", "clearance"};
        m_config.set(m_section, "type", std::to_string(m_type->GetSelection()));
        for (size_t i = 0; i < m_fields.size(); ++i)
            m_config.set(m_section, keys[i], into_u8(m_fields[i]->GetValue().Trim(true).Trim(false)));
        m_config.set(m_section, "mesh", into_u8(m_path));
        EndModal(wxID_OK);
    }

public:
    const std::string &verified_envelope() const { return m_saved_envelope; }
    NonPlanarHeadDialog(wxWindow *parent, AppConfig &config, const std::string &printer)
        : wxDialog(parent, wxID_ANY, t("Acabamento não planar — cabeça e bico"),
                   wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER),
          m_config(config), m_section(section_for(printer))
    {
        auto *root = new wxBoxSizer(wxVERTICAL);
        root->Add(new wxStaticText(this, wxID_ANY, t("Perfil da impressora: ") + from_u8(printer)), 0, wxEXPAND | wxALL, 10);
        auto *form = new wxFlexGridSizer(2, 6, 12);
        form->AddGrowableCol(1);
        form->Add(new wxStaticText(this, wxID_ANY, t("Tipo de bico")), 0, wxALIGN_CENTER_VERTICAL);
        m_type = new wxChoice(this, wxID_ANY);
        for (const char *name : {"Convencional", "Fluxo elevado / CHT", "Longo / Volcano", "Personalizado"})
            m_type->Append(t(name));
        const auto kind = m_config.get(m_section, "type");
        m_type->SetSelection(kind.size() == 1 && kind[0] >= '0' && kind[0] <= '3' ? kind[0] - '0' : 0);
        form->Add(m_type, 1, wxEXPAND);
        const char *labels[] = {"Diâmetro do bico", "Saliência livre do bico", "Ponta X no modelo", "Ponta Y no modelo",
                                "Ponta Z no modelo", "Folga adicional"};
        const char *keys[] = {"diameter", "exposed", "tip_x", "tip_y", "tip_z", "clearance"};
        const char *defaults[] = {"0.40", "2.0", "0", "0", "0", "0.50"};
        for (size_t i = 0; i < m_fields.size(); ++i) {
            const auto saved = m_config.get(m_section, keys[i]);
            form->Add(new wxStaticText(this, wxID_ANY, t(labels[i]) + " (mm)"), 0, wxALIGN_CENTER_VERTICAL);
            m_fields[i] = new wxTextCtrl(this, wxID_ANY, saved.empty() ? t(defaults[i]) : from_u8(saved));
            form->Add(m_fields[i], 1, wxEXPAND);
        }
        root->Add(form, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 10);
        auto *buttons = new wxBoxSizer(wxHORIZONTAL);
        auto *import = new wxButton(this, wxID_ANY, t("Importar STEP / STL..."));
        auto *remove = new wxButton(this, wxID_ANY, t("Retirar modelo"));
        buttons->Add(import, 0, wxRIGHT, 6);
        auto *ender = new wxButton(this, wxID_ANY, t("Cabeça Ender simplificada..."));
        buttons->Add(ender, 0, wxRIGHT, 6);
        ender->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { use_local_ender_head(); });
        buttons->Add(remove,0,wxRIGHT,6);
        auto *verify = new wxButton(this,wxID_ANY,t("Verificar envolvente"));
        buttons->Add(verify);
        verify->Bind(wxEVT_BUTTON,[this](wxCommandEvent &){update_head_info();verify_envelope();});
        root->Add(buttons, 0, wxLEFT | wxRIGHT | wxBOTTOM, 10);
        m_info = new wxStaticText(this, wxID_ANY, t("Sem modelo da cabeça."));
        root->Add(m_info, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 10);
        m_preview = new wxPanel(this, wxID_ANY, wxDefaultPosition, FromDIP(wxSize(680, 190)), wxBORDER_SIMPLE);
        m_preview->SetMinSize(FromDIP(wxSize(620, 160)));
        m_preview->SetBackgroundStyle(wxBG_STYLE_PAINT);
        m_preview->Bind(wxEVT_PAINT, [this](wxPaintEvent &) { paint(); });
        m_preview->Bind(wxEVT_SIZE, [this](wxSizeEvent &event) { m_preview->Refresh(); event.Skip(); });
        for (auto *field : m_fields)
            field->Bind(wxEVT_TEXT, [this](wxCommandEvent &) { m_preview->Refresh(); update_head_info(); if(m_confirm)m_confirm->SetValue(false); });
        m_confirm = new wxCheckBox(this,wxID_ANY,t("Confirmei a cabeça completa, incluindo o bico, ventiladores, posição da ponta e montagem real."));
        root->Add(m_confirm,0,wxEXPAND|wxLEFT|wxRIGHT|wxTOP,10);
        root->Add(m_preview, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);
        auto *note = new wxStaticText(this, wxID_ANY,
            t("Cruz laranja: ponta do bico no referencial original. STEP/STL em mm; Z para cima.\n"
              "Importa a cabeça com a ponta em (0,0,0) e a orientação X/Y/Z real.\n"
              "Depois de guardar, ativa Z contouring em Definições de impressão > Camadas e perímetros. "
              "Trajetórias não confirmadas permanecem planas. O modo é experimental; revê a pré-visualização."));
        root->Add(note, 0, wxEXPAND | wxALL, 10);
        auto *save_button = new wxButton(this, wxID_OK, t("Guardar"));
        auto *cancel = new wxButton(this, wxID_CANCEL, t("Cancelar"));
        auto *actions = new wxStdDialogButtonSizer();
        actions->AddButton(save_button);
        actions->AddButton(cancel);
        actions->Realize();
        root->Add(actions, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 10);
        save_button->SetDefault();
        import->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { browse(); });
        remove->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) {
            m_path.clear();
            m_preview_triangles.clear();
            m_full_triangles.clear();
            m_preview_bands.clear();
            if(m_confirm)m_confirm->SetValue(false);
            m_info->SetLabel(t("Sem modelo da cabeça."));
            m_preview->Refresh();
        });
        save_button->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { save(); });
        SetSizerAndFit(root);
        SetMinSize(GetSize());
        CentreOnParent();
        std::string saved_path;
        const bool had_saved_path = m_config.get(m_section, "mesh", saved_path);
        m_path = from_u8(saved_path);
        if (!m_path.empty()) {
            try { load_head(m_path); }
            catch (const std::exception &) {
                m_info->SetLabel(t("O modelo guardado não está acessível. Volta a importá-lo."));
            }
        } else if (!had_saved_path && wxFileName::FileExists(local_ender_head())) {
            // Optional private local model only. Never mark physical confirmation.
            try { load_head(local_ender_head(), true); }
            catch (const std::exception &) {
                m_info->SetLabel(t("Não foi possível abrir a cabeça Ender local. Volta a importá-la."));
            }
        }
    }
};

} // namespace Slic3r::GUI
