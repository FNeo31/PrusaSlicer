#!/usr/bin/env python3
"""Structural preflight for the actual UI routing patch; real wx smoke follows on Windows."""
from pathlib import Path
root = Path(__file__).resolve().parents[2]
app = (root / 'src/slic3r/GUI/GUI_App.cpp').read_text(encoding='utf-8')
frame = (root / 'src/slic3r/GUI/MainFrame.cpp').read_text(encoding='utf-8')
helper = (root / 'src/slic3r/GUI/ConfigMenuRouting.hpp').read_text(encoding='utf-8')
head = (root / 'src/slic3r/GUI/NonPlanarHeadDialog.hpp').read_text(encoding='utf-8')
section = app[app.index('wxMenu* GUI_App::get_config_menu('):app.index('void GUI_App::open_preferences(')]
assert 'bind_config_menu_commands(local_menu, config_id_base, int(ConfigMenuCnt)' in section
assert 'default:\n            event.Skip();' in section
assert 'first_id, first_id + count - 1' in helper
assert 'ConfigMenuRouting.hpp' in app
section = frame[frame.index('Não planar: cabeça e bico...'):frame.index('m_menubar->Append(configMenu')]
assert 'printer_technology() != ptFFF' in section and 'ShowModal() == wxID_OK' in section
assert 'verified_envelope()' in section and 'catch (const std::exception &e)' in section
assert 'Ender_FN_Head_Simplificada.stl' in head and 'mesh.AppendDir(t("heads"))' in head
assert 'load_head(path, true)' in head and 'load_head(local_ender_head(), true)' in head
assert '!had_saved_path && wxFileName::FileExists(local_ender_head())' in head
assert 'm_confirm->SetValue(false)' in head and 'if(m_confirm && m_confirm->GetValue())' in head
print('Source routing range, skip, FFF guard, modal error and local head confirm gates verified.')
