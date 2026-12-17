# Robot Control — Exam Projects

This repository collects the MATLAB/Simulink projects ("tavole") and slides for the
*Controllo dei Robot* (Robot Control) exam at the **University of Pisa**.

Authors: **Alberto Galligioni, Emanuele Rossi**. The slides are dated March–April 2026.

| Part | Topic | Code | Slides |
|---|---|---|---|
| **Tavola 1, part 1** | Kinematic and dynamic control of the 6-DOF **Epson ProSix C4L** manipulator | [`tavola 1/`](tavola%201) | `esposizione cdr/Tavola_1.pdf` |
| **Tavola 1, part 2** | Kinematic and dynamic control of a **fully actuated segway** (unicycle + rod) with a non-holonomic constraint, using quasi-velocities | [`tavola 1 - parte 2/`](tavola%201%20-%20parte%202), [`tavola 2/`](tavola%202) | `esposizione cdr/Tavola_1_parte_seconda.pdf` |
| **Tavola 2** | Reachability and observability analysis (linear and nonlinear) and feedback linearization of an **inverted pendulum on a unicycle** | [`tavola 2/`](tavola%202) (`Raggiungibilita.m`, `lieBracket.m`) | `esposizione cdr/Tavola_2.pdf` |
| **Further study** | Estimating the **region of asymptotic stability (RAS)** by integrating the dynamics backwards in time, and showing that the RAS boundary is an invariant set | [`tavola 3/`](tavola%203) | `RAS-1.pdf`, `esposizione cdr/Approfondimento_stima_RAS.pdf` |

All code and comments are in Italian. All models were saved with **MATLAB/Simulink R2025b**.

---

## Repository layout

```
.
├── RAS-1.pdf                         # Written report: RAS estimation by inverting the dynamics
├── esposizione cdr/                  # Exam slides (Beamer PDFs)
│   ├── Tavola_1.pdf
│   ├── Tavola_1_parte_seconda.pdf
│   ├── Tavola_2.pdf
│   └── Approfondimento_stima_RAS.pdf
├── tavola 1/                         # Epson ProSix C4L manipulator
├── tavola 1 - parte 2/               # Constrained segway: model + animations
├── tavola 2/                         # Segway: Tavola 1-part 2 variants + Tavola 2 analysis
└── tavola 3/Stima RAS/Lyapunov_Basic_RAS_Estimate/   # RAS estimation (course toolbox + our additions)
```

---

## Requirements

- MATLAB **R2025b** with **Simulink**.
- **Symbolic Math Toolbox**, for the DH kinematics, Jacobians, $M$, $C$, $G$ and Lie brackets.
- **Control System Toolbox**, for `ctrb`, `ctrbf` and `obsv` in Tavola 2.
- **Tavola 3 only:** [SOSTOOLS](https://github.com/oxfordcontrol/SOSTOOLS) and
  [SeDuMi](https://github.com/sqlp/sedumi). Both are third-party GPL libraries, so they are
  **not included** in this repository. Clone them into the Tavola 3 folder:

  ```bash
  cd "tavola 3/Stima RAS/Lyapunov_Basic_RAS_Estimate"
  git clone -b SOSTOOLS400 https://github.com/oxfordcontrol/SOSTOOLS.git
  git clone https://github.com/sqlp/sedumi.git
  ```

  `EvalSOS_ff.m` adds them to the path as `SOSTOOLS` and `sedumi`.

---

## Tavola 1, part 1: Epson ProSix C4L manipulator (`tavola 1/`)

**Model.** A 6-DOF anthropomorphic arm described by the Denavit–Hartenberg parameters below.
The link lengths are $l_1 = 0.32$, $l_2 = 0.40$, $l_3 = 0.10$, $l_4 = 0.30$, $l_5 = 0.065$ and
$l_6 = 0.20$ m. Each link is a uniform bar with linear density 7 kg/m.

| $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|
| 0 | −π/2 | $l_1$ | $q_1$ |
| $l_2$ | 0 | 0 | $q_2$ |
| 0 | π/2 | 0 | $q_3$ |
| 0 | −π/2 | $l_3+l_4$ | $q_4$ |
| 0 | −π/2 | 0 | $q_5-π/2$ |
| 0 | 0 | $l_5+l_6$ | $q_6$ |

**Setup.** The scripts share one workspace and are meant to be run section by section:

1. Run the first section of `inizializzazione.m`. It defines the symbolic joint variables, the
   link lengths and the masses.
2. Run `DH_table.m`. It builds the homogeneous transforms `Ta{i}` (`tim1i.m`) and the
   geometric Jacobian `J_geom` (`calcola_jacobiano_geometrico.m`).
3. Run the rest of `inizializzazione.m`. It sets the initial and desired configurations and the
   parameters for trajectory, path and redundancy control.

**Supporting functions:**

- `forward_kinematics.m` and `eulerZYX.m` compute the pose $\xi = [p;\ \text{roll, pitch, yaw}]$.
- `get_Janalitico.m` computes the analytic Jacobian.
- `J_geom_derivata.m`, `get_J_dot.m` and `compute_J_dot.m` compute $\dot J$.

### Kinematic control (Simulink)

| Model | Controller |
|---|---|
| `cinematico_postura.slx` | Posture regulation, $u = K J^{-1}(q)\,e$ |
| `cinematico_postura_ridondante.slx` | Redundant posture, $u = W^{-1}J^\top (J W^{-1} J^\top)^{-1} K e$ |
| `cinematico_traiettoria.slx` | Trajectory tracking, $u = J^{-1}(q)(\dot\xi_d + K e)$ |
| `cinematico_traccia.slx` | Path following on a circle at fixed height: $u = -J^R C_\xi^\top C K + J^R S(\xi)\,\alpha$ |
| `adattattivo_cinematico.slx` | Adaptive kinematic control with uncertain $\pi = [a_2, a_3, a_4]$ and update law $\dot{\hat\pi} = Y^\top e$ (`untitled.slx` is an earlier version) |

`animazioneee.m` animates the desired and actual end-effector paths from the `out` simulation
results.

### Dynamic model

- `calcola_M.m` builds the inertia matrix $M(q)$ from the link centres of mass and the bar
  inertias (`compute_bar_inertia_matrix.m`).
- `calcola_C.m` builds $C(q,\dot q)$ from the Christoffel symbols.
- `calcola_G.m` builds $G(q) = -\nabla U$.
- The results are saved in `M_matrix.mat`, `C_matrix.mat` and `G_matrix.mat` (symbolic) and in
  `M_fun.mat`, `C_fun.mat` and `G_fun.mat` (function handles).
- `evaluate_C.m` and `matriceC.m` are auto-generated numeric and symbolic versions of $C$
  (`genero_C_simul.m`, `salva_matrice_C.m`).

### Dynamic control (MATLAB scripts with Euler integration, plus `dynamic.slx`)

| Script | Controller |
|---|---|
| `postura_dinamico.m`, `dynamic.slx` | PD + gravity compensation, $\tau = G(q) + K_p e + K_d \dot e$ |
| `postura_computed_torque.m` | Computed torque for posture regulation |
| `create_trajectory_q.m` + `Lissajous_generator.m` → `traiettoria_computed_torque.m` | Computed torque tracking a Lissajous curve; joint references come from inverse kinematics |
| `BS_postura.m`, `traiettoria_BS.m` | Backstepping, $\tau = M\ddot q_r + C\dot q_r + G + K_d s + J^\top e_\xi$ |

---

## Tavola 1, part 2: Fully actuated constrained segway (`tavola 1 - parte 2/`)

**System.** A unicycle with a rod attached through a revolute joint. The generalised
coordinates are $q = [x, y, \theta, \alpha]$. There are three torques: wheel, steering and rod.

- $M(q)$ is in `compute_M.m`. `compute_symbolic_C.m` builds $C$ from the Christoffel symbols.
  `G` comes from the rod's potential energy.
- The non-holonomic rolling constraint is handled with **quasi-velocities**, $\dot q = S(q)\nu$,
  $\nu = [v, \omega, \dot\alpha]$. This gives the reduced dynamics
  $M_c\dot\nu + C_c\nu + G_c = \tau_c$, with $M_c = S^\top M S$, and so on.
- The controllers use **backstepping on the quasi-velocities**:
  $\tau_c = C_c\nu + G_c + M_c\dot\Gamma - P^{-1}K(\nu - \Gamma) - P^{-1}S^\top V_q^\top$.

**How to run:**

```matlab
cd 'tavola 1 - parte 2'
init_param                     % physical parameters, initial state, symbolic C and M
out = sim('tavola1_parte_due'); % stop time 100 s
unicycle_animation_tavola1      % or sbarra_animation_tavola1 / compare_animations(out, state0)
```

The model `tavola1_parte_due.slx` contains:

- the *non linear dynamics* block, which solves for $\ddot q$ and the constraint multiplier
  $\lambda$;
- three selectable controllers: **path following** (*controllo di traccia*), **trajectory
  tracking** (*controllo di traiettoria*, with error expressed in the unicycle frame) and
  **posture stabilisation** (*Lyapunov controller* after a change to polar coordinates);
- a trajectory generator.

`seno_cardinale.m` and `de_sinc.m` compute $\mathrm{sinc}$ and its derivative.

---

## `tavola 2/` folder

This folder contains:

- **Tavola 1, part 2 material:**
  - the same scripts as `tavola 1 - parte 2/`;
  - `tavola1.slx`, which is identical to `tavola1_parte_due.slx`;
  - `tavola1_parte2.slx`, a 20 s variant;
  - `untitled.slx`, an early path-following-only version;
  - the result images `tavola1_parte2_*.png` and `vincolato_bs_tavola1_parte2.png`.
- **Tavola 2 analysis:**
  - `Raggiungibilita.m` writes the segway as $\dot X = F(X) + H(X)u$ with 8 states. It then:
    - linearises around the origin;
    - checks reachability (`ctrb` gives rank 6: $y$ and $\dot y$ are not reachable) and the
      Kalman decomposition (`ctrbf`);
    - checks observability for different output choices (`obsv`);
    - computes the Lie brackets for nonlinear accessibility (`lieBracket.m`).
  - Run `init_param` first.

The feedback-linearization controller described in the Tavola 2 slides (outputs $\theta$ and
$\alpha$, relative degree 2 + 2, closed-loop poles at −1) is not included in this folder.

---

## Further study: RAS estimation by backward integration (`tavola 3/`)

The folder `Lyapunov_Basic_RAS_Estimate/` starts from the **course toolbox**. Our additions are:

- **RAS by inverting the dynamics.** Points on a small circle (or sphere) around the
  asymptotically stable equilibrium are integrated **backwards in time**. In Simulink this is a
  gain on the vector field. The resulting trajectories trace the boundary of the RAS, which is
  invariant.
  - `vector_field_RAS_inverse.m` + `RAS_inversione.slx`: 2D example, the unicycle path-following
    controller in `Unicycle_Path_Lin_Ctrl.m`. That file was modified to normalise the vector
    field, so the backward trajectories advance at constant speed.
  - `RAS_inverse_3D.m` + `pendolo_inverso_controllato_sim.slx`: 3D sweep for the controlled
    inverted pendulum.
  - `hahn.m`: Hahn's example system. `calcolo_RAS_al_ritroso.m`: post-processing.
  - Saved point clouds: `nuvola_uniciclo.mat` and `nuvola_vanderpol.mat`. Exported figures:
    `RAS_unicycle_*.pdf` and `RAS_inverted_pendulum_*.pdf`.
- **Small fixes to the toolbox scripts.** In `A_Lyapunov_Basic_RAS_Estimate.m`, `EvalSOS_ff.m`
  and `RAS_region_bound.m`: `double` instead of `eval`, symbolic inputs for SOSTOOLS, and new
  library paths.

The toolbox itself is a comparison baseline. It estimates the RAS with quadratic Lyapunov
functions (A), inner and outer boxes (B–E) and SOS programming (`EvalSOS_ff.m`). Its main script
`A_Lyapunov_Basic_RAS_Estimate.m` is meant to be run section by section. You select the
system by uncommenting one `ff = @...` line.

---

## Notes and known quirks

- **Run order in `tavola 1/`.** `inizializzazione.m` uses `Ta` (from `DH_table.m`), and
  `DH_table.m` uses the lengths defined in `inizializzazione.m`. Follow the order in the
  Tavola 1 setup above.
- **Absolute paths.** `animation_makefile.m` points to a non-existent absolute path
  (`.../controllo dei robot/tavola1/unicile_animation_tavola1.m`). `salva_matrice_C.m` writes
  to `~/Desktop/controllo dei robot/tavola 3`.
- **Hard-coded rod length.** `compare_animations.m` sets `l0 = 1` for the rod length. The value
  in `init_param.m` is 0.5.
- **Broken lines at the end of `Raggiungibilita.m`.** The last lines (`L3`, `L4`) use undefined
  variables (`f`) and will error. The earlier sections run correctly.
- **Duplicates.** `nuvola_unicilo.mat` is a near-duplicate of `nuvola_uniciclo.mat`.
  `seno_caridnale.m` duplicates `seno_cardinale.m`.
- **Empty file.** `calcolo_regressore_Y.m` is empty. The regressor computation is commented out
  at the end of `inizializzazione.m`.
- **Not in the repository** (see `.gitignore`):
  - Simulink caches, autosaves and backups;
  - unpacked copies of `.slx` archives;
  - the duplicate folder `tavola 2/tavola 1 - parte 2/`;
  - `.zip` archives;
  - the SOSTOOLS and SeDuMi libraries.
