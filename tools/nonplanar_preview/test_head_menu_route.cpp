// Actual wxWidgets menu dispatch, with the exact production ID-range helper.
// This is not a printer simulation or physical head test.
#include <wx/app.h>
#include <wx/frame.h>
#include <wx/dialog.h>
#include <wx/menu.h>
#include <iostream>
#include "ConfigMenuRouting.hpp"

class MenuRouteTestApp : public wxApp {
public:
    bool OnInit() override { SetExitOnFrameDelete(false); return true; }
};
wxIMPLEMENT_APP_NO_MAIN(MenuRouteTestApp);

int main(int argc, char **argv)
{
    if (!wxEntryStart(argc, argv)) { std::cerr << "wx initialization failed\n"; return 1; }
    if (!wxTheApp || !wxTheApp->CallOnInit()) { wxEntryCleanup(); return 2; }
    int failures = 0;
    auto require = [&](bool value, const char* message) {
        if (!value) { std::cerr << message << '\n'; ++failures; }
    };
    auto *frame = new wxFrame(nullptr, wxID_ANY, "Nonplanar routing regression");
    auto *bar = new wxMenuBar;
    auto *legacy = new wxMenu;
    auto *fixed = new wxMenu;
    const int legacy_base = wxWindow::NewControlId(2);
    const int fixed_base = wxWindow::NewControlId(2);
    const int legacy_custom = wxNewId();
    const int fixed_custom = wxNewId();
    legacy->Append(legacy_base, "Legacy native config");
    legacy->Append(legacy_custom, "Legacy head dialog");
    fixed->Append(fixed_base, "Fixed native config");
    fixed->Append(fixed_custom, "Fixed head dialog");
    bar->Append(legacy, "Legacy");
    bar->Append(fixed, "Fixed");
    frame->SetMenuBar(bar);
    int legacy_known = 0, legacy_head = 0, current_known = 0, current_head = 0;
    // Reproduce the old catch-all menu switch; its default did not Skip().
    legacy->Bind(wxEVT_MENU, [&](wxEvent &event) {
        if (event.GetId() == legacy_base) ++legacy_known;
    });
    frame->Bind(wxEVT_MENU, [&](wxCommandEvent &) { ++legacy_head; }, legacy_custom);
    Slic3r::GUI::bind_config_menu_commands(fixed, fixed_base, 2, [&](wxEvent &event) {
        if (event.GetId() == fixed_base) ++current_known;
        else event.Skip();
    });
    frame->Bind(wxEVT_MENU, [&](wxCommandEvent &) {
        ++current_head;
        // Construct a real modal window and dismiss it immediately via its own
        // pending event; this verifies the callback can enter a modal loop.
        wxDialog dialog(frame, wxID_ANY, "Head dialog routing smoke");
        dialog.CallAfter([&dialog]() { dialog.EndModal(wxID_CANCEL); });
        require(dialog.ShowModal() == wxID_CANCEL, "modal callback did not return normally");
    }, fixed_custom);
    // Match the native menu action path used by MSW when the user clicks.
    legacy->MSWCommand(0, static_cast<WXWORD>(legacy_base));
    legacy->MSWCommand(0, static_cast<WXWORD>(legacy_custom));
    require(legacy_known == 1 && legacy_head == 0, "legacy swallowed-event reproduction failed");
    fixed->MSWCommand(0, static_cast<WXWORD>(fixed_base));
    fixed->MSWCommand(0, static_cast<WXWORD>(fixed_custom));
    require(current_known == 1 && current_head == 1, "fixed native/menu callback counts incorrect");
    delete frame;
    wxTheApp->OnExit();
    wxEntryCleanup();
    if (failures) return 3;
    std::cout << "Legacy route reproduced; native config and frame-bound head modal each called exactly once.\n";
    return 0;
}
