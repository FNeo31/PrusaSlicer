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
OutputBaseFilename=PrusaSlicer_2.9.8_HybridScarf_Update_x64
CloseApplications=yes
RestartApplications=no
WizardStyle=modern
[Files]
Source: "C:\b\src\Release\PrusaSlicer.dll"; DestDir: "{app}"; Flags: ignoreversion
[Code]
function GetBinaryType(FileName: String; var BinaryType: Cardinal): Boolean;
  external 'GetBinaryTypeW@kernel32.dll stdcall';

function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Target, ProgramPath, Backup, Version, UpdateBackup: String;
  BinaryType: Cardinal;
  BackupIndex: Integer;
begin
  Target := ExpandConstant('{app}\PrusaSlicer.dll');
  ProgramPath := ExpandConstant('{app}\prusa-slicer.exe');
  Backup := Target + '.before-hybrid';
  Result := 'Select the existing PrusaSlicer 2.9.8 x64 installation folder.';
  if not FileExists(Target) then Exit;
  if not GetBinaryType(ProgramPath, BinaryType) then Exit;
  if BinaryType <> 6 then Exit; { SCS_64BIT_BINARY }
  if not GetVersionNumbersString(ProgramPath, Version) then Exit;
  if Copy(Version, 1, 6) <> '2.9.8.' then Exit;
  { Keep the first backup and preserve the currently installed DLL before each later update. }
  if FileExists(Backup) then begin
    UpdateBackup := Target + '.before-hybrid-update-';
    BackupIndex := 1;
    Backup := UpdateBackup + IntToStr(BackupIndex);
    while FileExists(Backup) do begin
      BackupIndex := BackupIndex + 1;
      Backup := UpdateBackup + IntToStr(BackupIndex);
    end;
  end;
  Result := 'Cannot back up the original DLL.';
  if FileCopy(Target, Backup, True) then Result := '';
end;
