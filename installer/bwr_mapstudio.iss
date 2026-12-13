; ============================================================================
; BWR Map Studio -- Inno Setup 6 Windows Installer Script
; Produces: BWR-MapStudio-<AppVersion>-Setup.exe
;
; Build example:
;   ISCC.exe /DAppVersion=v1.0.0 /DDistDir=dist /Orelease-out installer\bwr_mapstudio.iss
;
; User work caches live in %LOCALAPPDATA%\BWRMapStudio\work and are ALWAYS
; preserved across upgrades and uninstalls.
; ============================================================================

#ifndef AppVersion
  #define AppVersion "v1.0.0"
#endif

#ifndef DistDir
  #define DistDir "..\dist"
#endif

#ifndef SetupIconPath
  #define SetupIconPath "..\tools\mapstudio\gui\studio.ico"
#endif

#define AppName "BWR Map Studio"
#define AppExeName "BWR-MapStudio.exe"
#define CliExeName "bwr-bake.exe"
#define AppPublisher "Bot Warfare Reborn Contributors"
#define AppURL "https://github.com/FoxAndBirch/bwr-map-studio"

[Setup]
AppId={{8E3D2F6A-5C14-4B9E-A821-3D7C9E4F6120}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher={#AppPublisher}
AppPublisherURL={#AppURL}
AppSupportURL={#AppURL}/issues
AppUpdatesURL={#AppURL}/releases
DefaultDirName={localappdata}\BWRMapStudio\app
DefaultGroupName={#AppName}
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputDir=..\release-out
OutputBaseFilename=BWR-MapStudio-{#AppVersion}-Setup
#ifexist SetupIconPath
SetupIconFile={#SetupIconPath}
#endif
UninstallDisplayIcon={app}\{#AppExeName}
UninstallDisplayName={#AppName} {#AppVersion}
Compression=lzma2/ultra64
SolidCompression=yes
WizardStyle=modern
CloseApplications=yes

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked
Name: "autoupdate"; Description: "Automatically check for updates from GitHub Releases"; GroupDescription: "Updates:"; Flags: checkedonce

[Files]
; Frozen BWR-MapStudio.exe (and optional sibling bwr-bake.exe if staged in DistDir)
Source: "{#DistDir}\BWR-MapStudio.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#DistDir}\bwr-bake.exe"; DestDir: "{app}"; Flags: ignoreversion skipifsourcedoesntexist

; Documentation
Source: "..\README.md"; DestDir: "{app}"; Flags: ignoreversion skipifsourcedoesntexist
Source: "..\CHANGELOG.md"; DestDir: "{app}"; Flags: ignoreversion skipifsourcedoesntexist
Source: "..\LICENSE"; DestDir: "{app}"; Flags: ignoreversion skipifsourcedoesntexist

[Icons]
Name: "{userprograms}\{#AppName}\{#AppName}"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"
Name: "{userprograms}\{#AppName}\Uninstall {#AppName}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\{#AppExeName}"; Description: "{cm:LaunchProgram,{#StringChange(AppName, '&', '&&')}}"; Flags: nowait postinstall skipifsilent
Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"; Flags: nowait postinstall; Check: ShouldSilentRelaunch

[UninstallDelete]
Type: files; Name: "{app}\install_meta.json"

[Code]
const
  TH32CS_SNAPPROCESS = $00000002;
  INVALID_HANDLE_VALUE = $FFFFFFFF;

type
  TProcessEntry32W = record
    dwSize: DWORD;
    cntUsage: DWORD;
    th32ProcessID: DWORD;
    th32DefaultHeapID: Cardinal;
    th32ModuleID: DWORD;
    cntThreads: DWORD;
    th32ParentProcessID: DWORD;
    pcPriClassBase: Longint;
    dwFlags: DWORD;
    szExeFile: array[0..259] of WideChar;
  end;

function CreateToolhelp32Snapshot(dwFlags, th32ProcessID: DWORD): THandle;
  external 'CreateToolhelp32Snapshot@kernel32.dll stdcall';
function Process32FirstW(hSnapshot: THandle; var lppe: TProcessEntry32W): BOOL;
  external 'Process32FirstW@kernel32.dll stdcall';
function Process32NextW(hSnapshot: THandle; var lppe: TProcessEntry32W): BOOL;
  external 'Process32NextW@kernel32.dll stdcall';
function CloseHandle(hObject: THandle): BOOL;
  external 'CloseHandle@kernel32.dll stdcall';

{ Image-name-only process check via Toolhelp32 (never reads process command lines). }
function IsProcessRunning(const TargetExe: string): Boolean;
var
  Snap: THandle;
  Entry: TProcessEntry32W;
  ExeName: string;
  TargetLower: string;
  I: Integer;
begin
  Result := False;
  TargetLower := Lowercase(TargetExe);
  Snap := CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
  if Snap = INVALID_HANDLE_VALUE then
    Exit;
  try
    Entry.dwSize := SizeOf(Entry);
    if Process32FirstW(Snap, Entry) then
    begin
      repeat
        ExeName := '';
        for I := 0 to 259 do
        begin
          if Entry.szExeFile[I] = #0 then
            Break;
          ExeName := ExeName + Entry.szExeFile[I];
        end;
        if Lowercase(ExeName) = TargetLower then
        begin
          Result := True;
          Break;
        end;
        Entry.dwSize := SizeOf(Entry);
      until not Process32NextW(Snap, Entry);
    end;
  finally
    CloseHandle(Snap);
  end;
end;

function IsAnyAppProcessRunning(): Boolean;
begin
  Result := IsProcessRunning('{#AppExeName}') or IsProcessRunning('{#CliExeName}');
end;

function EnsureAppClosed(const ActionLabel: string): Boolean;
var
  Choice: Integer;
  Ticks: Integer;
begin
  Result := True;
  if WizardSilent() then
  begin
    Ticks := 0;
    while IsAnyAppProcessRunning() and (Ticks < 80) do
    begin
      Sleep(250);
      Ticks := Ticks + 1;
    end;
    if IsAnyAppProcessRunning() then
      Result := False;
    Exit;
  end;

  while IsAnyAppProcessRunning() do
  begin
    Choice := SuppressibleMsgBox(
      '{#AppName} ({#AppExeName} or {#CliExeName}) is currently running.' + #13#10 + #13#10 +
      'Please close {#AppName} and finish any active bakes before ' + ActionLabel + ', then click Retry.' + #13#10 +
      'Your cached map work in %LOCALAPPDATA%\BWRMapStudio\work will not be touched.',
      mbError, MB_RETRYCANCEL, IDCANCEL);
    if Choice = IDCANCEL then
    begin
      Result := False;
      Exit;
    end;
  end;
end;

function ShouldSilentRelaunch(): Boolean;
begin
  Result := WizardSilent() and (ExpandConstant('{param:RELAUNCH|0}') = '1');
end;

function StripLeadingV(const Ver: string): string;
begin
  Result := Ver;
  if (Length(Result) > 1) and ((Result[1] = 'v') or (Result[1] = 'V')) then
    Delete(Result, 1, 1);
end;

function JsonEscape(const S: string): string;
begin
  Result := S;
  StringChangeEx(Result, '\', '\\', True);
  StringChangeEx(Result, '"', '\"', True);
end;

function ReadJsonStringField(const Raw, Key: string): string;
var
  Needle: string;
  P, StartIdx, EndIdx: Integer;
begin
  Result := '';
  Needle := '"' + Key + '"';
  P := Pos(Needle, Raw);
  if P = 0 then
    Exit;
  P := P + Length(Needle);
  while (P <= Length(Raw)) and ((Raw[P] = ' ') or (Raw[P] = ':') or (Raw[P] = #9)) do
    P := P + 1;
  if (P > Length(Raw)) or (Raw[P] <> '"') then
    Exit;
  StartIdx := P + 1;
  EndIdx := StartIdx;
  while (EndIdx <= Length(Raw)) and (Raw[EndIdx] <> '"') do
    EndIdx := EndIdx + 1;
  if EndIdx <= Length(Raw) then
    Result := Copy(Raw, StartIdx, EndIdx - StartIdx);
end;

procedure WriteUpdaterMetaAndPrefs();
var
  MetaPath, PrefsDir, PrefsPath: string;
  ExistingAnsi: AnsiString;
  ExistingText, SkippedVer, LastChecked, LastAttempted, AutoStr, JsonText: string;
begin
  MetaPath := ExpandConstant('{app}\install_meta.json');
  SaveStringToFile(
    MetaPath,
    '{' + #10 +
    '  "install_type": "setup",' + #10 +
    '  "version": "' + JsonEscape(StripLeadingV('{#AppVersion}')) + '"' + #10 +
    '}' + #10,
    False);

  PrefsDir := ExpandConstant('{localappdata}\BWRMapStudio');
  ForceDirectories(PrefsDir);
  PrefsPath := PrefsDir + '\updater.json';

  if WizardSilent() then
  begin
    { Preserve existing user updater.json untouched during silent updates. }
    if FileExists(PrefsPath) then
      Exit;
    AutoStr := 'true';
    SkippedVer := '';
    LastChecked := '';
    LastAttempted := '';
  end
  else
  begin
    if WizardIsTaskSelected('autoupdate') then
      AutoStr := 'true'
    else
      AutoStr := 'false';
    SkippedVer := '';
    LastChecked := '';
    LastAttempted := '';
    if FileExists(PrefsPath) and LoadStringFromFile(PrefsPath, ExistingAnsi) then
    begin
      ExistingText := String(ExistingAnsi);
      SkippedVer := ReadJsonStringField(ExistingText, 'skipped_version');
      LastChecked := ReadJsonStringField(ExistingText, 'last_checked_utc');
      LastAttempted := ReadJsonStringField(ExistingText, 'last_attempted_apply_version');
    end;
  end;

  JsonText :=
    '{' + #10 +
    '  "auto_check": ' + AutoStr + ',' + #10 +
    '  "skipped_version": "' + JsonEscape(SkippedVer) + '",' + #10 +
    '  "last_checked_utc": "' + JsonEscape(LastChecked) + '",' + #10 +
    '  "last_attempted_apply_version": "' + JsonEscape(LastAttempted) + '"' + #10 +
    '}' + #10;
  SaveStringToFile(PrefsPath, JsonText, False);
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if CurStep = ssPostInstall then
    WriteUpdaterMetaAndPrefs();
end;

function InitializeSetup(): Boolean;
begin
  Result := EnsureAppClosed('installing');
end;

function InitializeUninstall(): Boolean;
begin
  Result := EnsureAppClosed('uninstalling');
end;
