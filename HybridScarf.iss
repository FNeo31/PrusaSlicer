[Setup]
AppName=PrusaSlicer Hybrid Scarf (unofficial)
AppVersion=2.9.8
DefaultDirName={autopf}\Prusa3D\PrusaSlicer
DisableDirPage=no
AppendDefaultDirName=no
DirExistsWarning=no
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
Uninstallable=no
OutputDir=Output
OutputBaseFilename=PrusaSlicer_2.9.8_HybridScarf_V2_Update_x64
WizardStyle=modern
[Files]
Source: "C:\b\src\Release\prusa-slicer.dll"; DestDir: "{app}"; Flags: ignoreversion
[Code]
function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Target, Backup, Version: String;
begin
  Target := ExpandConstant('{app}\prusa-slicer.dll');
  Backup := Target + '.before-hybrid';
  Result := 'Select the existing PrusaSlicer 2.9.8 x64 installation folder.';
  if not FileExists(Target) then Exit;
  if not GetVersionNumbersString(ExpandConstant('{app}\prusa-slicer.exe'), Version) then Exit;
  if Copy(Version, 1, 6) <> '2.9.8.' then Exit;
  Result := 'Backup already exists. Restore the original DLL before updating again.';
  if FileExists(Backup) then Exit;
  Result := 'Cannot back up the original DLL.';
  if FileCopy(Target, Backup, True) then Result := '';
end;
