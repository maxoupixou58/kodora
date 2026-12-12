; Windows installer of Kodora (Inno Setup 6.4 or later).
;
; Installs Kodora for the current user, without administrator rights, in
; %LOCALAPPDATA%\Programs\Kodora:
;   bin\      uv.exe, and kd, kodora and kodora-app (added to the user's PATH)
;   wheels\   the Kodora wheel (new projects use it until Kodora is on PyPI)
;   tools\    Kodora's own Python environment (made by `uv tool install`)
;   python\   the Python that uv downloads for it (needs Internet)
; The Start menu gets a "Kodora" shortcut to the app. Uninstalling removes
; all of it; the user's projects stay. If uv fails, Setup says why and
; stops before installing anything.
;
; Built by the CI (.github/workflows/wheels.yml), see installer/README.md:
;   iscc /DAppVersion=0.4.0 /DWheel=kodora-0.4.0-cp311-abi3-win_amd64.whl kodora.iss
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
; RedirectionGuard (on by default since Inno Setup 6.7) stops a process from
; following the junctions that non-elevated programs made, and uv, started
; by Setup, inherits it: uv makes such a junction for the Python it
; installs (python\cpython-3.13-...), then could not use it ("untrusted
; mount point", error 448, on Windows 11). It protects installers that run
; as administrator from the user's junctions; this one runs as the user
; and writes only in the user's own folder, so it has nothing to protect.
RedirectionGuard=no

[Languages]
Name: "en"; MessagesFile: "compiler:Default.isl"
Name: "fr"; MessagesFile: "compiler:Languages\French.isl"

[CustomMessages]
en.InstallingKodora=Installing Kodora and its Python (downloaded from the Internet)...
fr.InstallingKodora=Installation de Kodora et de son Python (téléchargé depuis Internet)...
en.UvFailed=Kodora could not be installed: uv stopped with code %1.%n%n%2%nPython is downloaded during the installation: if the error is about a download, check your Internet connection, then run the installer again.%n%nFull log: %3
fr.UvFailed=Kodora n'a pas pu être installé : uv s'est arrêté avec le code %1.%n%n%2%nPython est téléchargé pendant l'installation : si l'erreur parle d'un téléchargement, vérifiez votre connexion Internet, puis relancez l'installateur.%n%nJournal complet : %3
en.UvNotStarted=Kodora could not be installed: uv did not start (%1).%n%nFull log: %2
fr.UvNotStarted=Kodora n'a pas pu être installé : uv n'a pas démarré (%1).%n%nJournal complet : %2
en.CopyFailed=Kodora could not be installed: %1 could not be written. Check that the disk is not full, then run the installer again.
fr.CopyFailed=Kodora n'a pas pu être installé : impossible d'écrire %1. Vérifiez que le disque n'est pas plein, puis relancez l'installateur.
en.AppMissing=Kodora could not be installed: uv finished, but %1 is missing. An antivirus may have removed it: look at its history, then run the installer again.%n%nFull log: %2
fr.AppMissing=Kodora n'a pas pu être installé : uv a terminé, mais %1 manque. Un antivirus l'a peut-être supprimé : regardez son historique, puis relancez l'installateur.%n%nJournal complet : %2
en.AppComment=Create, run and debug robots
fr.AppComment=Créer, lancer et déboguer des robots

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Dirs]
; Made by InstallKodora before Setup copies its files: removed when empty
; at uninstall, as if Setup had made them.
Name: "{app}"; Flags: uninsalwaysuninstall
Name: "{app}\wheels"; Flags: uninsalwaysuninstall

[Files]
; uv installs Kodora from these (InstallKodora) before they are copied
; here: if uv fails, Setup stops with nothing installed.
Source: "build\uv.exe"; DestDir: "{app}\bin"; Flags: ignoreversion
Source: "build\{#Wheel}"; DestDir: "{app}\wheels"; Flags: ignoreversion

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

{ `uv tool install` of the wheel, with every folder of uv in the installation
  folder: it does not depend on (or change) another uv or Python of the
  computer. Its cache is temporary. Called just before Setup installs its
  files: if it fails, Setup shows why and stops, with nothing installed
  (a previous installation stays as it was). (No braces in these comments:
  the first closing brace ends the comment.) }
procedure InstallKodora;
var
  App, Wheel, Params, Problem: String;
  ResultCode: Integer;
  Fresh, Started: Boolean;
begin
  App := ExpandConstant('{app}');
  Fresh := not DirExists(App);
  WizardForm.StatusLabel.Caption := CustomMessage('InstallingKodora');
  { uv runs from the temporary folder, and installs the wheel from where it
    stays: new projects take it from there (direct_url.json). }
  ExtractTemporaryFile('uv.exe');
  ExtractTemporaryFile('{#Wheel}');
  Wheel := App + '\wheels\{#Wheel}';
  Problem := '';
  if not (ForceDirectories(App + '\wheels') and
          CopyFile(ExpandConstant('{tmp}\{#Wheel}'), Wheel, False)) then
    Problem := FmtMessage(CustomMessage('CopyFailed'), [Wheel]);

  if Problem = '' then begin
    SetEnvironmentVariable('UV_TOOL_DIR', App + '\tools');
    SetEnvironmentVariable('UV_TOOL_BIN_DIR', App + '\bin');
    SetEnvironmentVariable('UV_PYTHON_INSTALL_DIR', App + '\python');
    SetEnvironmentVariable('UV_PYTHON_BIN_DIR', App + '\python\bin');
    Params := 'tool install --force --no-config --no-progress --managed-python' +
      ' --python {#Python} --link-mode copy' +
      ' --cache-dir "' + ExpandConstant('{tmp}\uv-cache') + '"' +
      ' "' + Wheel + '"';
    Log('Running: uv ' + Params);
    UvOutput := '';
    try
      Started := ExecAndLogOutput(ExpandConstant('{tmp}\uv.exe'), Params, App,
        SW_SHOWNORMAL, ewWaitUntilTerminated, ResultCode, @KeepUvOutput);
    except
      Started := False;
      ResultCode := 0;
      Log(GetExceptionMessage);
    end;
    if not Started then
      Problem := FmtMessage(CustomMessage('UvNotStarted'), [
        SysErrorMessage(ResultCode), ExpandConstant('{log}')])
    else if ResultCode <> 0 then
      Problem := FmtMessage(CustomMessage('UvFailed'), [
        IntToStr(ResultCode), UvOutput, ExpandConstant('{log}')])
    else if not FileExists(App + '\bin\kodora-app.exe') then
      Problem := FmtMessage(CustomMessage('AppMissing'), [
        App + '\bin\kodora-app.exe', ExpandConstant('{log}')]);
  end;

  if Problem <> '' then begin
    Log(Problem);
    if Fresh then
      DelTree(App, True, True, True);
    SuppressibleMsgBox(Problem, mbCriticalError, MB_OK, IDOK);
    { Stops Setup (exit code 3) before it installs anything. }
    Abort;
  end;
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if CurStep = ssInstall then
    InstallKodora
  else if CurStep = ssPostInstall then begin
    ChangeUserPath(BinDir, True);
    { The app started at the end of the installation inherits this PATH: it
      finds uv without waiting for a new session. }
    SetEnvironmentVariable('PATH', GetEnv('PATH') + ';' + BinDir);
  end;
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
