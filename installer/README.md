# Windows installer

`kodora.iss` is an [Inno Setup](https://jrsoftware.org/isinfo.php) script
(version 6.4 or later). It makes `kodora-setup.exe`, which installs Kodora
for the current user, without administrator rights, in
`%LOCALAPPDATA%\Programs\Kodora`:

| Folder | What | Made by |
|---|---|---|
| `bin\` | `uv.exe`, and `kd`, `kodora`, `kodora-app` (in the user's PATH) | the installer and uv |
| `wheels\` | the Kodora wheel: new projects use it until Kodora is on PyPI | the installer |
| `tools\` | Kodora's own Python environment | `uv tool install` |
| `python\` | the Python of that environment, downloaded by uv | `uv tool install` |

It also adds a "Kodora" shortcut to the Start menu (and, if chosen, to the
desktop), which opens the app. Projects then use the same Python as Kodora
(`kd run` gives it to `uv sync`), so nothing more is downloaded for them.

Uninstalling (Settings > Apps, or `unins000.exe`) removes the folder, the
shortcuts and the PATH entry. The user's projects stay.

Limits:

- Internet is needed during the installation: uv downloads Python.
- The installer is not signed, so Windows SmartScreen warns about it ("More
  info", then "Run anyway"). Signing comes with the first public release.

## How it is built

The CI builds it on every push to `main`
(`.github/workflows/wheels.yml`, job "Build the installer"), from the
Windows x64 wheel and a pinned `uv.exe` checked against its published
SHA-256. The job "Try the installer as a user" then installs it silently,
creates and runs two robots with the installed `kd`, and uninstalls it. The
installer is uploaded as the workflow artifact `installer-windows-x64`;
nothing is published.

To build it by hand on Windows, with Inno Setup installed:

1. Put `uv.exe` (the version of `UV_VERSION` in `wheels.yml`) and the
   Windows x64 wheel in `installer\build\`.
2. In `installer\`, run:

   ```powershell
   & "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe" /DAppVersion=0.0.1 /DWheel=kodora-0.0.1-cp311-abi3-win_amd64.whl kodora.iss
   ```

The installer is written to `installer\build\kodora-setup.exe`.

To update uv, change `UV_VERSION` and `UV_SHA256` in `wheels.yml` (the
SHA-256 is in the `uv-x86_64-pc-windows-msvc.zip.sha256` file of the uv
release).
