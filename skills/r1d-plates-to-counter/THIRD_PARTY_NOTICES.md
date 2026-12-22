# Third-party notices

English | [中文](THIRD_PARTY_NOTICES.zh.md)

This package bundles two files that come from Unitree Robotics' `unitree_ros` repository. They keep their original
license, reproduced in full below.

## Bundled files

| File in this package | Origin | Change | sha256 |
|---|---|---|---|
| `src/r1d_plates/models/r1d.urdf` | `unitree_ros`, `robots/r1d_description/r1d.urdf` | none (byte-identical to the upstream file) | `39ad1a206c34c3deecd33745ccda0c0c94ece4195f674dfbaf950f567f08809c` |
| `src/r1d_plates/models/r1d_calibrated.urdf` | the same upstream file | 98 lines differ: the `<inertial>` block (`origin`, `mass`, `inertia`) of the 14 arm links and the `<dynamics>` of the 14 arm joints | `ba8828685a366053620b720657ae1bdb2f10c72cda7c77150cdf53919618bc7d` |

- Upstream repository: <https://github.com/unitreerobotics/unitree_ros>
- Upstream path: `robots/r1d_description/r1d.urdf`
- License: BSD 3-Clause (below)
- `src/r1d_plates/models/r1d.urdf` is the kinematics and joint-limit model used by
  `src/r1d_plates/kinematics.py` (`paths.urdf_path()`) and, as a fallback when `$R1D_URDF` is not set, by the controller
  `src/r1d_plates/controller/r1ctl_ff.py`; `src/r1d_plates/models/r1d_calibrated.urdf` is the model the gravity
  feed-forward (`src/r1d_plates/controller/armff.py`) loads. The meshes the URDFs reference (`meshes/*.STL`) are not
  part of this package.

## Other third-party software (not bundled)

- `unitree_sdk2py` (Unitree Robotics, BSD 3-Clause) is imported by `src/r1d_plates/controller/r1ctl_ff.py` and by
  `scripts/nx_preflight.sh`; it comes from the vendor environment on the robot and is not copied into this package.
- `numpy`, `scipy`, `opencv-python`, `paramiko` are ordinary dependencies (`requirements.txt`).

## BSD 3-Clause License

Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
