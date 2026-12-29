# Licences

**Our code, policies, results, pictures and films:** BSD-3-Clause, see [LICENSE](LICENSE).

**Robot models of others.** The licence text is in the folder of each robot.

| Folder | Source | Licence | Changes |
|---|---|---|---|
| `robots/g1` | Unitree, [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit 1eb6642 | BSD-3-Clause | none |
| `robots/h2` | Unitree, [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit 1eb6642 | BSD-3-Clause | none |
| `robots/go1` | Unitree, from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) through [mjlab](https://github.com/mujocolab/mjlab) 1.6.2 | BSD-3-Clause | motors, collision shapes and colours in `go1.xml` |
| `robots/anymal_c` | ANYbotics, from MuJoCo Menagerie, commit f392afa | BSD-3-Clause | names, motors, collision shapes, rotor inertia (assumed) and joint ranges in `anymal_c.xml` |
| `robots/franka` | Franka Emika, from MuJoCo Menagerie, commit 0b8773a | Apache-2.0 | none |
| `robots/kuka_iiwa14` | KUKA, from Drake and MuJoCo Menagerie, commit 0b8773a | BSD-3-Clause | none |

Added when the models are loaded (`pain_policy/walkers.py`, `arms.py`): locked waist, wrist and head joints of the humanoids; a simple gripper, joint damping and rotor inertia of the KUKA (assumed). The torque and speed limits of the KUKA are approximate and were not checked against its data sheet.

Gains, torque limits and action scale of the Go1 come from mjlab (Apache-2.0), gains and pose of the G1 and H2 from Unitree's own training tasks (BSD-3-Clause).

Names of robots and companies belong to their owners. This project is not connected with them.
