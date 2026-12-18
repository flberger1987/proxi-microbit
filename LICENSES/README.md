# License scope

Project code without a separate license identifier is available under GPL-3.0-only. See the [GNU GPL version 3](../LICENSE). Earlier releases identified the project as Apache-2.0. That grant remains in effect for the versions already released. Existing SPDX notices continue to apply, including Apache-2.0 on the embedded code and simulator adapters. Third-party components retain their own licenses. Proxi and micro:bit are names of their respective products. This community project is independent.

## Firmware

The HEX and OTA images target the Nordic nRF52833 on the BBC micro:bit V2. They incorporate code from nRF Connect SDK v3.4.2, Zephyr, nrfx, Mbed TLS, Oberon, Picolibc and the GCC runtime. Nordic-specific components have their own conditions, including restrictions on target hardware. Read the notices in this directory before redistribution. The firmware and the desktop program run separately and communicate over Bluetooth or USB. The dashboard can copy the board image unchanged.

## Desktop

The dashboard uses PyQt6 under GPLv3 and Qt 6 from the PyQt6-Qt6 wheels. The packages use dynamically linked libraries. The packaged application includes notices for Python dependencies. The release tag contains the corresponding project sources, build scripts and the exact Python package versions. Qt source archives for matching versions are available from the [Qt download archive](https://download.qt.io/archive/qt/). See [Riverbank's PyQt license information](https://www.riverbankcomputing.com/software/pyqt/intro) and [PyInstaller's licensing terms](https://pyinstaller.org/en/stable/license.html). The compiler used to build the Windows simulation helper is a build dependency.

Keep the notices intact. Do not copy third-party images, recordings or code into the repository unless you have permission to share them.
