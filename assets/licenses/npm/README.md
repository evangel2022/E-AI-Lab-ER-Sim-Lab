# Bundled web runtime — third-party license texts (P6)

These license texts are copied verbatim from the installed packages in
`web/node_modules/` (versions locked in `web/package-lock.json`). They cover the
third-party code and fonts that are **distributed in the prebuilt web bundle**
`web/dist/` of the P6 release package:

| File | Package | Installed version | License |
|---|---|---|---|
| `react-LICENSE.txt` | `react` | 19.3.1 | MIT |
| `react-dom-LICENSE.txt` | `react-dom` | 19.3.1 | MIT |
| `scheduler-LICENSE.txt` | `scheduler` (react-dom dependency) | 0.28.0 | MIT |
| `three-LICENSE.txt` | `three` | 0.188.0 | MIT |
| `jetbrains-mono-OFL.txt` | `@fontsource-variable/jetbrains-mono` | 5.3.1 | SIL OFL 1.1 |
| `space-grotesk-OFL.txt` | `@fontsource-variable/space-grotesk` | 5.3.1 | SIL OFL 1.1 |
| `instrument-serif-OFL.txt` | `@fontsource/instrument-serif` | 5.3.1 | SIL OFL 1.1 |

Notes:

- `web/dist` is a Vite production build; `web/package.json` is `private` and lists
  these as runtime dependencies. Build-time-only tools (`vite`, `typescript`,
  `playwright-core`, `ws`, `@vitejs/plugin-react`, `@types/*`) are not shipped in
  the bundle and remain under their own licenses (see `P6_LICENSE_AUDIT.json`).
- The files are read-only copies; do not edit them. Re-copy from `node_modules`
  if the locked versions change (`scripts/p6_license_audit.py` checks presence).
- This directory does **not** relicense any third-party component; the original
  copyright and license terms apply. See `THIRD_PARTY_LICENSES.md` for the full
  inventory and `P6_LICENSE_AUDIT.md` for the audit result.
