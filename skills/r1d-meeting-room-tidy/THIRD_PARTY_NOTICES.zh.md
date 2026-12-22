# 第三方声明

[English](THIRD_PARTY_NOTICES.md) | 中文

本 skill 包内含两个来自 Unitree Robotics `unitree_ros` 仓库的文件，保留其原始许可。许可以英文原文为准，全文见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

## 包内的第三方文件

| 包内文件 | 来源 | 改动 | sha256 |
|---|---|---|---|
| `src/r1d.urdf` | `unitree_ros` 的 `robots/r1d_description/r1d.urdf` | 无（与上游逐字节相同） | `39ad1a206c34c3deecd33745ccda0c0c94ece4195f674dfbaf950f567f08809c` |
| `src/models/r1d_calibrated.urdf` | 同一个上游文件 | 98 行不同：14 个手臂 link 的 `<inertial>`（`origin`、`mass`、`inertia`）和 14 个手臂 joint 的 `<dynamics>` | `ba8828685a366053620b720657ae1bdb2f10c72cda7c77150cdf53919618bc7d` |

- 上游仓库：<https://github.com/unitreerobotics/unitree_ros>
- 上游路径：`robots/r1d_description/r1d.urdf`
- 许可：BSD 3-Clause（版权归 Unitree Robotics；条款全文见英文文件）
- `src/r1d.urdf` 是控制器（`src/r1ctl_ff.py`）、`src/kin.py` 以及经由它的手臂求解（`src/mrarm.py`）用的运动学与关节限位模型；`src/models/r1d_calibrated.urdf` 是可选的重力前馈（`src/armff.py`，只有 `R1CTL_FF` 大于 0 时 `src/r1ctl_ff.py` 才导入它）读来取连杆质量的模型。URDF 引用的网格（`meshes/*.STL`）不在本包内。

## 其它第三方软件（未随包分发）

- `unitree_sdk2py`（Unitree Robotics，BSD 3-Clause）由 `src/r1ctl_ff.py`、`src/temps.py` 和 `src/sc.py` 导入；来自机器人上的厂商环境，没有复制进本包。
- `numpy`、`scipy`、`opencv-python`、`paramiko` 是普通依赖（见 `requirements.txt`）。

## BSD 3-Clause 许可

版权声明和三条再分发条件、免责声明以英文原文为准：

- 版权：Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")，All rights reserved.
- 再分发源码须保留版权声明、条件列表和免责声明；再分发二进制须在文档和/或其它材料中重现上述内容。
- 未经事先书面许可，不得用版权所有者或贡献者的名字为衍生产品背书。
- 本软件按“原样”提供，不附带任何明示或默示担保；版权所有者或贡献者不对任何损害负责。

完整英文条款在 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
