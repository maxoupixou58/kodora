; Windows installer of Kodora (Inno Setup 6.4 or later).
;
; Installs Kodora for the current user, without administrator rights, in
; %LOCALAPPDATA%\Programs\Kodora:
;   bin\      uv.exe, and kd, kodora and kodora-app (added to the user's PATH)
;   wheels\   the Kodora wheel (new projects use it until Kodora is on PyPI)
;   tools\    Kodora's own Python environment (made by `uv tool install`)
;   python\   the Python that uv downloads for it (needs Internet)
; The Start menu gets a "Kodora" shortcut to the app. Uninstalling removes
; all of it; the user's projects stay.
;
; Built by the CI (.github/workflows/wheels.yml), see installer/README.md:
;   iscc /DAppVersion=0.0.1 /DWheel=kodora-0.0.1-cp311-abi3-win_amd64.whl kodora.iss
; with build\uv.exe and build\<the wheel> next to this file.

#ifndef AppVersion
  #error Give the version of Kodora: iscc /DAppVersion=...
#endif
#ifndef Wheel
  #error Give the file name of the wheel in build\: iscc /DWheel=...
#endif

; The Python version that uv installs for Kodora.
#define Python "3.13"

[Setup]
AppId={{5EAA249D-9061-42D6-A488-C1A39129B850}
AppName=Kodora
AppVersion={#AppVersion}
AppPublisher=Kodora contributors
AppPublisherURL=https://github.com/maxoupixou58/kodora
AppSupportURL=https://github.com/maxoupixou58/kodora/issues
; Per user: %LOCALAPPDATA%\Programs\Kodora, no administrator rights.
PrivilegesRequired=lowest
DefaultDirName={autopf}\Kodora
DisableDirPage=yes
DisableProgramGroupPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
; The user's PATH changes: tell Windows (new terminals and the Start menu
; then see `kd`).
ChangesEnvironment=yes
OutputDir=build
OutputBaseFilename=kodora-setup
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ShowLanguageDialog=auto
; Always write a log in %TEMP% (Setup Log *.txt): it holds uv's output.
SetupLogging=yes

[Languages]
Name: "en"; MessagesFile: "compiler:Default.isl"
Name: "fr"; MessagesFile: "compiler:Languages\French.isl"

[CustomMessages]
en.InstallingKodora=Installing Kodora and its Python (downloaded from the Internet)...
fr.InstallingKodora=Installation de Kodora et de son Python (téléchargé depuis Internet)...
en.UvFailed=Kodora could not be installed: uv stopped with code %1.%n%n%2%nPython is downloaded during the installation: check your Internet connection, then run the installer again.%n%nFull log: %3
fr.UvFailed=Kodora n'a pas pu être installé : uv s'est arrêté avec le code %1.%n%n%2%nPython est téléchargé pendant l'installation : vérifiez votre connexion Internet, puis relancez l'installateur.%n%nJournal complet : %3
en.UvNotStarted=Kodora could not be installed: uv did not start (%1).%n%nFull log: %2
fr.UvNotStarted=Kodora n'a pas pu être installé : uv n'a pas démarré (%1).%n%nJournal complet : %2
en.AppComment=Create, run and debug robots
fr.AppComment=Créer, lancer et déboguer des robots

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "build\uv.exe"; DestDir: "{app}\bin"; Flags: ignoreversion
; Once the wheel is copied, uv installs Kodora from it (InstallKodora). If
; that fails, the installation stops and everything is undone.
Source: "build\{#Wheel}"; DestDir: "{app}\wheels"; Flags: ignoreversion; AfterInstall: InstallKodora

[Icons]
Name: "{autoprograms}\Kodora"; Filename: "{app}\bin\kodora-app.exe"; WorkingDir: "{userdocs}"; Comment: "{cm:AppComment}"
Name: "{autodesktop}\Kodora"; Filename: "{app}\bin\kodora-app.exe"; WorkingDir: "{userdocs}"; Comment: "{cm:AppComment}"; Tasks: desktopicon

[Run]
Filename: "{app}\bin\kodora-app.exe"; WorkingDir: "{userdocs}"; Description: "{cm:LaunchProgram,Kodora}"; Flags: nowait postinstall skipifsilent

[UninstallDelete]
; Made by uv, not by the installer itself.
Type: filesandordirs; Name: "{app}\bin"
Type: filesandordirs; Name: "{app}\tools"
Type: filesandordirs; Name: "{app}\python"

[Code]
function SetEnvironmentVariable(lpName: String; lpValue: String): BOOL;
  external 'SetEnvironmentVariableW@kernel32.dll stdcall';

var
  { The last lines that uv printed, shown if it fails. }
  UvOutput: String;

function BinDir: String;
begin
  Result := ExpandConstant('{app}\bin');
end;

{ Path (a list separated by ";") without Dir. }
function PathWithout(Path, Dir: String): String;
var
  Rest, Entry: String;
  I: Integer;
begin
  Result := '';
  Rest := Path + ';';
  while Rest <> '' do begin
    I := Pos(';', Rest);
    Entry := Copy(Rest, 1, I - 1);
    Delete(Rest, 1, I);
    if (Trim(Entry) <> '') and
       (CompareText(RemoveBackslashUnlessRoot(Trim(Entry)), RemoveBackslashUnlessRoot(Dir)) <> 0) then begin
      if Result <> '' then
        Result := Result + ';';
      Result := Result + Entry;
    end;
  end;
end;

{ Adds Dir at the end of the user's PATH (once), or removes it. }
procedure ChangeUserPath(Dir: String; Add: Boolean);
var
  Path: String;
begin
  if not RegQueryStringValue(HKEY_CURRENT_USER, 'Environment', 'Path', Path) then
    Path := '';
  Path := PathWithout(Path, Dir);
  if Add then begin
    if Path <> '' then
      Path := Path + ';';
    Path := Path + Dir;
  end;
  if not RegWriteExpandStringValue(HKEY_CURRENT_USER, 'Environment', 'Path', Path) then
    Log('Could not change the user''s PATH');
end;

procedure KeepUvOutput(const S: String; const Error, FirstLine: Boolean);
begin
  Log('uv: ' + S);
  UvOutput := UvOutput + S + #13#10;
  if Length(UvOutput) > 1500 then
    UvOutput := '...' + Copy(UvOutput, Length(UvOutput) - 1500, 1501);
end;

{ Removes what uv made, after a failure. }
procedure RemoveUvFolders;
begin
  DelTree(ExpandConstant('{app}\tools'), True, True, True);
  DelTree(ExpandConstant('{app}\python'), True, True, True);
end;

{ `uv tool install` of the wheel, with every folder of uv in the installation
  folder: it does not depend on (or change) another uv or Python of the
  computer. Its cache is temporary. (No braces in these comments: the first
  closing brace ends the comment.) }
procedure InstallKodora;
var
  App, Params: String;
  ResultCode: Integer;
  Started: Boolean;
begin
  App := ExpandConstant('{app}');
  WizardForm.StatusLabel.Caption := CustomMessage('InstallingKodora');
  SetEnvironmentVariable('UV_TOOL_DIR', App + '\tools');
  SetEnvironmentVariable('UV_TOOL_BIN_DIR', App + '\bin');
  SetEnvironmentVariable('UV_PYTHON_INSTALL_DIR', App + '\python');
  SetEnvironmentVariable('UV_PYTHON_BIN_DIR', App + '\python\bin');
  Params := 'tool install --force --no-config --no-progress --managed-python' +
    ' --python {#Python} --link-mode copy' +
    ' --cache-dir "' + ExpandConstant('{tmp}\uv-cache') + '"' +
    ' "' + App + '\wheels\{#Wheel}"';
  Log('Running: uv ' + Params);
  UvOutput := '';
  try
    Started := ExecAndLogOutput(App + '\bin\uv.exe', Params, App, SW_SHOWNORMAL,
      ewWaitUntilTerminated, ResultCode, @KeepUvOutput);
  except
    Started := False;
    ResultCode := 0;
    Log(GetExceptionMessage);
  end;
  if not Started then begin
    RemoveUvFolders;
    { (A line of the script must not start with "[": that starts a section.) }
    RaiseException(FmtMessage(CustomMessage('UvNotStarted'), [
      SysErrorMessage(ResultCode), ExpandConstant('{log}')]));
  end;
  if ResultCode <> 0 then begin
    RemoveUvFolders;
    RaiseException(FmtMessage(CustomMessage('UvFailed'), [
      IntToStr(ResultCode), UvOutput, ExpandConstant('{log}')]));
  end;
  ChangeUserPath(BinDir, True);
  { The app started at the end of the installation inherits this PATH: it
    finds uv without waiting for a new session. }
  SetEnvironmentVariable('PATH', GetEnv('PATH') + ';' + BinDir);
end;

procedure RegisterInUse(const Filename: String);
begin
#if Ver < EncodeVer(7, 0, 0)
  RegisterExtraCloseApplicationsResource(False, ExpandConstant(Filename));
#else
  RegisterExtraCloseApplicationsResource(ExpandConstant(Filename));
#endif
end;

{ Programs of a previous installation that would keep their files in use. }
procedure RegisterExtraCloseApplicationsResources;
begin
  RegisterInUse('{app}\bin\kodora-app.exe');
  RegisterInUse('{app}\bin\kd.exe');
  RegisterInUse('{app}\bin\kodora.exe');
  RegisterInUse('{app}\tools\kodora\Scripts\python.exe');
  RegisterInUse('{app}\tools\kodora\Scripts\pythonw.exe');
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
begin
  if CurUninstallStep = usPostUninstall then
    ChangeUserPath(BinDir, False);
end;
