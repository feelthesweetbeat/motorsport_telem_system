# License

Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>, developed with the help of
Claude Code.

This project is free software: you can redistribute it and/or modify it under
the terms of the **GNU General Public License as published by the Free Software
Foundation, either version 3 of the License, or (at your option) any later
version** (GPL-3.0-or-later). The full text is in [LICENSE](LICENSE). It is
distributed in the hope that it will be useful, but **without any warranty**;
without even the implied warranty of merchantability or fitness for a particular
purpose.

## Why GPL

The firmware is one binary that statically links the libraries below, and one of
them, `SD`, is GPL-3.0-or-later. A combined work containing it can only be
distributed under terms compatible with the GPL, so the GPL is the licence that
keeps the whole project consistent. The Arduino core is LGPL-2.1-or-later, which
permits that combination (LGPL section 3 allows relicensing to the GPL); the
rest are permissive and compatible with it.

Because the licence travels with the firmware binary, anyone you give a
`.bin` to is entitled to the corresponding source: this repository, at the
commit it was built from, plus `toolchain.md` for how it was built.

## Third-party components

All versions are pinned in [toolchain.md](toolchain.md), or for the Android
viewer in [android/README.md](android/README.md).

| Component | Licence | In this repo as | Used by |
|---|---|---|---|
| [ArduinoCore-sam](https://github.com/arduino/ArduinoCore-sam) | LGPL-2.1-or-later (per source headers; the repo has no `LICENSE` file) | submodule | firmware (linked) |
| [SD](https://github.com/arduino-libraries/SD) | **GPL-3.0-or-later** | source in `third_party/`, **modified** (`third_party/SD/VENDORED.md`) | firmware (linked) |
| [DueTimer](https://github.com/ivanseidel/DueTimer) | MIT, (c) 2015 Ivan Seidel | submodule | firmware (linked) |
| I2Cdev | MIT, (c) 2013 Jeff Rowberg | source in `third_party/` | firmware (linked) |
| MPU9150 | MIT, (c) 2012 Jeff Rowberg | source in `third_party/` | firmware (linked) |
| WiseChipHUD | "Public domain" (SparkFun Electronics, per file header) | source in `third_party/` | firmware (linked) |
| PySide6 / Qt | LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only | pip, not vendored | GUI |
| pyqtgraph | MIT | pip, not vendored | GUI |
| numpy | BSD-3-Clause (and others) | pip, not vendored | GUI |
| pyserial | BSD | pip, not vendored | GUI |
| Kotlin standard library | Apache-2.0 | fetched by Gradle, not vendored | Android viewer |

Each library keeps its own licence and copyright notice; none of them is
relicensed by this file. The submodules carry their own `LICENSE` files where
upstream provides one; so does the vendored `SD`, whose changed files say so in
their headers.

If you distribute the packaged GUI (`gui/build_exe.ps1`), the bundle contains Qt
under the LGPL, which carries its own obligations (notices, and the ability to
replace the Qt libraries). That bundle has not been audited for this.

## Data

Track centrelines in `gui/tracks/` are derived from OpenStreetMap, (c)
OpenStreetMap contributors, available under the
[Open Database Licence](https://opendatacommons.org/licenses/odbl/); each file
records its source in its `attribution` field. Map tiles are fetched on demand
from a third-party service and are **not** distributed with this repository.
Recorded telemetry logs are not distributed either.
