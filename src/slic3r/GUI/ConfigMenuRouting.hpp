#pragma once
#include <wx/menu.h>
#include <utility>

namespace Slic3r::GUI {

// Configuration menu IDs occupy a wxWindow::NewControlId(count) reservation.
// A catch-all handler on wxMenu consumes unrelated frame-bound commands on
// Windows before wx can dispatch them to the owning frame.
template <class Handler>
inline void bind_config_menu_commands(wxMenu* menu, int first_id, int count, Handler&& handler)
{
    menu->Bind(wxEVT_MENU, std::forward<Handler>(handler), first_id, first_id + count - 1);
}

} // namespace Slic3r::GUI
