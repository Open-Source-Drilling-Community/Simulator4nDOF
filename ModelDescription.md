# Simulator4nDOF: the mechanical and hydraulic models

This document describes the equations that the simulator solves, as they are implemented in `Simulator/`. Two models run in the same time loop (`Simulator/Solver.cs`):
- **The mechanical model** (section 2). Transient torque and drag of the drill string, with four degrees of freedom per node: axial, torsional, and two lateral. It is described in SPE 230785-MS [1].
- **The transient hydraulic model** (section 3). Pressures and flow in the string, the bit nozzles, the annulus and the open hole, by the method of characteristics of Cayeux [2]. It has Newtonian and generalised Newtonian wall friction, and an optional correction for the eccentricity and rotation of the string from Cayeux's thesis [3].

The rest of the document:
- section 4: how the two models are coupled;
- section 5: the tests that check them;
- section 6: the references.

Contents:
1. [Introduction](#simulator4ndof-the-mechanical-and-hydraulic-models)
2. [Mechanical model](#2-mechanical-model)
3. [Hydraulic model](#3-hydraulic-model)
4. [Coupling between the models](#4-coupling-between-the-models)
5. [Validation](#5-validation)
6. [References](#6-references)

**Conventions common to both models.**
- SI units, with angles in radians and rotational speeds in rad/s.
- MD is the measured depth along the well. TVD, written $z$, is the true vertical depth, positive downwards. $g=9.81$ m/s².
- Each section defines its own symbols. Where the two models use the same letter, its meaning is local to its section.

## 2. Mechanical model

The mechanical model computes the transient motion of the drill string in the well:
- axial and torsional motion;
- lateral motion, with wall contact and friction;
- the top drive at the top and the bit–rock interaction at the bit.

It is a lumped-parameter model with four degrees of freedom per node, described in SPE 230785-MS [1].
- The code is in `Simulator/`, and the paths in this section are relative to it.
- The equations of motion are in `SimulatorModels/LumpedElementModel.cs`, the only model that runs.
- `SimulatorModels/FiniteElementModel.cs` is an older single-grid model that is never instantiated.

### 2.1 Conventions and degrees of freedom

- **Numbering.** Nodes are numbered from the top of the string (0) to the bit.
- **Axial and torsional.** The axial displacement $z$ is positive downwards. $z$ and the twist angle $\varphi$ are measured from the reference configuration: the string as built, unstressed.
- **Lateral.** $X$ and $Y$ are measured from the hole axis, in a local frame at each node: $Y$ along the high-side vector $\mathbf h$, $X$ along $\mathbf t\times\mathbf h$, with $\mathbf t$ the tangent of the well path. The polar coordinates are $r=\sqrt{X^2+Y^2}$ and the whirl angle $\psi=\operatorname{atan2}(Y,X)$.
- **Loads.** The tension $T$ is positive in tension. $M$ is the torque in the pipe, and $\Gamma$ a torque in an equation of motion.
- **Units.** SI, with angles in radians and rotational speeds in rad/s, even in fields whose names say RPM.

| Grid | Nodes | Degrees of freedom |
|---|---|---|
| axial–torsional | $j=0\dots N_a-1$ | $z_j$, $\varphi_j$ and their rates $\dot z_j$, $\omega_j$ |
| lateral | $i=0\dots N_l-1$ | $X_i$, $Y_i$ and their rates |
| top drive | – | $\varphi_{td}$, $\omega_{td}$; its axial position $z_{td}$ is prescribed |
| bit | – | 5 depth-of-cut cells $l_q$ |

### 2.2 Discretisation

**Lateral elements** (`DataModel/ParameterModel/SimulatorDrillString.cs`).
- Consecutive parts of components of the same type are merged into sections, with length-weighted properties.
- A section shorter than `MinimumElementLength` (default 1 m; 0 disables it), such as the bit, is merged with its neighbour away from the bit (towards the bit for the top section). The merged section keeps the mass $\sum\rho AL$, the rotary inertia $\sum\rho JL$, the series compliances $L/(EA)=\sum L_k/(E_kA_k)$, $L/(GJ)=\sum L_k/(G_kJ_k)$ and $L/(EI)=\sum L_k/(E_kI_k)$, and the length-averaged areas. Its outer radius, used for the wall contact and the clearance, is the largest of the two, as is its tool-joint outer diameter. Without this, the bending stiffness, which grows as $1/L^3$ while the node mass grows as $L$, made the stable time step of a 0.35 m bit about $6\times10^{-5}$ s, below the inner step.
- A section of length $L_s$ gets $n_s=\max\left(\lfloor L_s/\Delta L\rfloor,1\right)$ elements of length $L_s/n_s$, so the element lengths lie in $[\Delta L,2\Delta L)$.
- $\Delta L$ is `Config.LengthBetweenLumpedElements`: 30 m by default in the service, 5 m in the simulator's own `Configuration`.
- Each element $k$ has its length $L_k$, density $\rho_k$, moduli $E_k$ and $G_k$, steel area $A_k$, inner area $A_{in,k}=\pi d_i^2/4$, outer area $A_{o,k}=A_k+A_{in,k}=\pi d_o^2/4$, polar moment $J_k$, and second moment $I_k=\frac\pi4\left(R_o^4-R_i^4\right)$ (or its equivalent value after merging a short section).

**Axial–torsional elements.**
- Each groups $m$ consecutive lateral elements of a section (`LateralElementsPerAxialElement`, default 5).
- Groups shorter than `MinimumAxialElementLength` (default 10 m) are merged with a neighbour.
- Every axial node is also a lateral node.
- The equivalent properties keep the mass, the rotary inertia and the series compliance:

$$
L_e=\sum_kL_k,\qquad A_e=\frac{\sum_kA_kL_k}{L_e},\qquad \rho_e=\frac{\sum_k\rho_kA_kL_k}{A_eL_e},\qquad J_e=\frac{\sum_k\rho_kJ_kL_k}{\rho_eL_e},
\qquad \frac{L_e}{E_eA_e}=\sum_k\frac{L_k}{E_kA_k},\qquad \frac{L_e}{G_eJ_e}=\sum_k\frac{L_k}{G_kJ_k}
$$

**Transfer between the grids.** Lateral node $i$ lies at the local coordinate $\xi_i\in[0,1]$ of axial element $e(i)$.
- Axial and torsional quantities are interpolated linearly to the lateral nodes: $u_i=(1-\xi_i)\,u_{e(i)}+\xi_i\,u_{e(i)+1}$.
- The friction force and torque computed at the lateral nodes return as consistent nodal loads, the transpose of the interpolation: $(1-\xi_i)F_i$ goes to node $e(i)$ and $\xi_iF_i$ to node $e(i)+1$.

**Masses and stiffnesses.**

$$
m_j=\sum_{e\ni j}\tfrac12\rho_eA_eL_e,\qquad J_j=\sum_{e\ni j}\tfrac12\rho_eJ_eL_e,\qquad k_e=\frac{E_eA_e}{L_e},\qquad g_e=\frac{G_eJ_e}{L_e}
$$

$$
m_i=\sum_{k\ni i}\tfrac12\rho_kA_kL_k,\qquad m_{f,i}=\sum_{k\ni i}\tfrac12\rho_fA_kL_k
$$

- $m_{f,i}$ is the added mass of the fluid: the fluid density `Configuration.FluidDensity` times the steel volume.
- Damping is of Rayleigh type, with a mass-proportional coefficient $a$ and a stiffness-proportional coefficient $b$ per direction. The defaults are $a_z=a_\varphi=0.35$ s⁻¹, $b_z=b_\varphi=0.006$ s and $a_l=b_l=0$.

**Moving string.**
- The string is built at its full length. Elements above the top of the string at the start are inactive.
- When the top node has moved down by more than the length of the top axial element, the next inactive group is activated at the top: a new stand.
- The node positions are kept, and the model is rebuilt.

### 2.3 Axial and torsional motion

$$
m_j\ddot z_j=k_{j-1}(z_{j-1}-z_j)+k_j(z_{j+1}-z_j)+b_z\left[k_{j-1}(\dot z_{j-1}-\dot z_j)+k_j(\dot z_{j+1}-\dot z_j)\right]-a_zm_j\dot z_j+F^\mu_{z,j}+\delta_{j0}F_{td}-\delta_{j,N_a-1}W_{bit}
$$

$$
J_j\dot\omega_j=g_{j-1}(\varphi_{j-1}-\varphi_j)+g_j(\varphi_{j+1}-\varphi_j)+b_\varphi\left[g_{j-1}(\omega_{j-1}-\omega_j)+g_j(\omega_{j+1}-\omega_j)\right]-a_\varphi J_j\omega_j-\Gamma^\mu_j+\delta_{j0}\Gamma_c-\delta_{j,N_a-1}\Gamma_{bit}
$$

The terms beyond the ends vanish ($k_{-1}=k_{N_a-1}=0$, likewise for $g$). The top drive is attached through a virtual element with the stiffness of the top element:

$$
F_{td}=k_0(z_{td}-z_0)+b_zk_0(v_{td}-\dot z_0),\qquad
\Gamma_c=g_0(\varphi_{td}-\varphi_0)+b_\varphi g_0(\omega_{td}-\omega_0),\qquad
I_{td}\,\dot\omega_{td}=\Gamma_m-\Gamma_c
$$

- $I_{td}=2900$ kg·m² is the inertia of the top drive, and $\Gamma_m$ the motor torque from the controller (section 2.8).
- $F^\mu_{z,j}$ and $\Gamma^\mu_j$ are the wall friction of the lateral nodes, as consistent loads (section 2.6).
- $\Gamma_{bit}\ge0$ is the torque on bit of the bit–rock model (section 2.7), which resists the forward rotation. With the optional mud motor it is the motor torque, whose reaction acts on the string.
- $W_{bit}$ is the weight on bit of the bit–rock model (section 2.7), the axial reaction of the rock on the bit; it is zero off bottom.
- The axial equation contains no gravity and no fluid pressure. $z$ is a perturbation about the static state. Weight and buoyancy act through the static tension of the lateral model (section 2.5).

### 2.4 Lateral motion

$$
(m_i+m_{f,i})\ddot X_i=F^{el}_{X,i}+F^{ps}_{X,i}+F^{fl}_{X,i}+F^{ub}_{X,i}-a_lm_i\dot X_i+F^{bK}_{X,i}-F^c_i\cos\psi_i+F^\mu_{X,i}
$$

$$
(m_i+m_{f,i})\ddot Y_i=F^{el}_{Y,i}+F^{ps}_{Y,i}+F^{fl}_{Y,i}+F^{ub}_{Y,i}-a_lm_i\dot Y_i+F^{bK}_{Y,i}-F^c_i\sin\psi_i+F^\mu_{Y,i}
$$

**Elastic force.** Each lateral element couples its two nodes through a bending stiffness and a geometric stiffness from the tension and the pressures:

$$
k_{b,k}=\frac{\pi^4E_kI_k}{2L_k^3},\qquad \gamma_k=\frac{\pi^2}{2L_k},\qquad k^g_k=\tfrac12\left(T_k+T_{k+1}\right)\gamma_k+k^p_k
$$

$$
k^p_k=4(1-2\nu_k)\left[A_{o,k}\left(p_{a,k}-p^h_{a,k}\right)-A_{in,k}\left(p_{s,k}-p^h_{s,k}\right)\right]\gamma_k,\qquad \nu_k=\frac{E_k}{2G_k}-1
$$

$$
F^{el}_{X,i}=-\left(\tilde B^L_iX_{i-1}+\tilde B^M_iX_i+\tilde B^R_iX_{i+1}\right),\qquad
\tilde B^L_i=\min\left(-k_{b,i-1}-k^g_{i-1},\,0\right),\quad
\tilde B^M_i=\max\left(k_{b,i-1}+k_{b,i}+k^g_{i-1}+k^g_i,\,0\right),\quad
\tilde B^R_i=\min\left(-k_{b,i}-k^g_i,\,0\right)
$$

$F^{el}_Y$ is the same in $Y$. In these formulas:
- Element terms beyond the ends are zero, so both ends are laterally free.
- When the compression exceeds the bending stiffness, the clamps remove the coupling and the element behaves like a string. This is how buckling is limited.
- The stiffness-proportional damping $F^{bK}$ uses the bending stiffness alone.
- $T_k$ is the tension at the node (section 2.5).
- $p_s$ and $p_a$ are the string and annulus pressures, and $p^h_s$ and $p^h_a$ their hydrostatic parts, from the static fluid model of section 2.5. $k^p$ is computed when the model is built.

**Pre-stress from the well path.** Distributed loads $q^n$ and $q^b$, along the principal normal $\mathbf n$ and the binormal of the well path, are lumped at the nodes and turned into the local frame by the tool-face angle $\alpha_i$, the angle from $\mathbf h$ to $\mathbf n$:

$$
F^{ps}_{X,i}=F^n_i\sin\alpha_i+F^b_i\cos\alpha_i,\qquad F^{ps}_{Y,i}=F^n_i\cos\alpha_i-F^b_i\sin\alpha_i
$$

Their expressions are in section 2.5. In a straight inclined hole this reduces to the buoyant weight pushing the string to the low side, $F^{ps}_Y=-w\sin\theta\,L$.

**Rotating fluid.** The model of the fluid in the clearance rotating at half the pipe speed, with the added mass $m_{f,i}$ and the fluid damping $c_f=3000$ N·s/m:

$$
F^{fl}_{X,i}=m_{f,i}\left(\tfrac14\omega_i^2X_i-\omega_i\dot Y_i\right)-c_f\left(\dot X_i+\tfrac12\omega_iY_i\right),\qquad
F^{fl}_{Y,i}=m_{f,i}\left(\tfrac14\omega_i^2Y_i+\omega_i\dot X_i\right)-c_f\left(\dot Y_i-\tfrac12\omega_iX_i\right)
$$

$\omega_i$ is the pipe speed interpolated at the node.

**Mass unbalance.** $(me)_i=\sum_{k\ni i}\tfrac12e_k\rho_kA_kL_k$ is the unbalance of the node, with an eccentricity $e_k=0.05\,R_{o,k}$ of each element's centre of mass:

$$
F^{ub}_{X,i}=(me)_i\left(\omega_i^2\cos\varphi_i+\dot\omega_i\sin\varphi_i\right),\qquad
F^{ub}_{Y,i}=(me)_i\left(\omega_i^2\sin\varphi_i-\dot\omega_i\cos\varphi_i\right)
$$

### 2.5 Static fluid, tension and pre-stress

The mechanics uses a static fluid: no flow and no friction loss (`DataModel/ParameterModel/SimulatorFlow.cs`). The pressure, temperature and density profiles, their hydrostatic parts, the buoyant weight and the well-path quantities are computed when the parameters are built, then again after every 1 m of bit travel and at every new element, at the reference MDs of the nodes.

**Pressure, temperature and density** in the string and the annulus are integrated by an adaptive Runge–Kutta–Fehlberg method. The march starts at the surface datum (MD 0, TVD 0): the string at the stand-pipe pressure, the annulus at the wellhead pressure and the geothermal temperature. It then goes from node to node along MD. Over each step the TVD changes linearly, with the slope $z'=dz/ds$:

$$
\frac{dp}{ds}=\rho g\,z',\qquad \frac{dT}{ds}=\gamma_T(z)\,z',\qquad \frac{d\rho}{ds}=\frac{\partial\rho}{\partial p}\frac{dp}{ds}+\frac{\partial\rho}{\partial T}\frac{dT}{ds}
$$

- $\rho(p,T)$ is the polynomial law of section 3.5, and $\gamma_T(z)$ is the geothermal gradient at the TVD.
- Nodes at or above the datum take the surface values.
- The hydrostatic parts are integrated over the TVD from the same datum, by the trapezoid rule: $p^h_i=\sum_{k\le i}\tfrac12g\left(\rho_k+\rho_{k-1}\right)\left(z_k-z_{k-1}\right)$, with $z_{-1}=0$ and $\rho_{-1}$ the density at the datum.
- So for a fluid at rest, $p-p^h$ is the surface pressure at every node.

**Buoyant weight.** The default buoyancy-factor method, with $\rho_{st}=7850$ kg/m³ and $\rho_a$, $\rho_{in}$ the annulus and string densities:

$$
w=g\,\mathrm{BF}\,\rho_{st}A,\qquad \mathrm{BF}=\frac{A_o\left(1-\rho_a/\rho_{st}\right)-A_{in}\left(1-\rho_{in}/\rho_{st}\right)}{A_o-A_{in}}
$$

- $\rho_{st}A\,\mathrm{BF}=\rho_{st}A-\rho_aA_o+\rho_{in}A_{in}$: the weight of the steel, minus that of the annulus fluid it displaces, plus that of the fluid inside (Archimedes). It holds the pressure forces of the fluid at rest on the ends and on every shoulder, so no pressure-area force is added at the changes of diameter.
- An element above the surface datum stands in air: with the fluid at rest the mud level inside the string is that of the annulus. Its densities are multiplied by the fraction of its length below MD 0.

An explicit method that integrates the pressures over the tool joints and the pipe body is the alternative (`UseBuoyancyFactor = false`).

**Static tension.** It is the effective tension: the integral of the axial gradient $\sigma'_k=w_k\cos\bar\theta_k$ from the bit, plus the Poisson effect of the pressures above their hydrostatic parts. $\sigma'_k$ is constant over element $k$, so the integral is $\sum_{k\ge i}\sigma'_kL_k$, and zero at the bit:

$$
T^s_i=\int_{bit}^{s_i}\sigma'\,ds+(1-2\nu)\left[A_o\left(p_a-p^h_a\right)-A_{in}\left(p_s-p^h_s\right)\right]_i
$$

- The true axial force in the steel is $T^s-p_aA_o+p_{in}A_{in}$; it differs from the effective tension where the pressure is not zero, and jumps at the shoulders. The effective tension is continuous, and it is the tension of the lateral equilibrium with the buoyant weight (Lubinski).
- At the surface datum the two are equal, so $T^s$ at the top is the static hookload.
- `SimulatorTest/StaticForceBalanceTests.cs` checks $T^s$ at every node against a balance of the true forces on the raw parts (steel weight, pressure on the bit end and on every shoulder), in vertical and deviated wells, with and without tool joints and BHA steps.

**Tension and torque at the lateral nodes.** The elastic tension $k_e(z_{e+1}-z_e)$ and torque $g_e(\varphi_e-\varphi_{e+1})$ of the axial–torsional elements are averaged at their nodes and interpolated to the lateral nodes:

$$
T_i=T^s_i+T^{el}_i,\qquad M_i,\qquad M'_i=\frac{M_{e+1}-M_e}{L_e}
$$

The geometric stiffness uses $T_i$ of the current inner step. The pre-stress is computed once per outer step.

**Well path** (`DataModel/ParameterModel/SimulatorTrajectory.cs`). The inclination $\theta$ and azimuth $\beta$ are interpolated at the reference MD of the nodes and differentiated along the string by finite differences:

$$
\kappa=\sqrt{\theta'^2+\beta'^2\sin^2\theta},\qquad
\tau=\frac{(\theta'\beta''-\theta''\beta')\sin\theta}{\kappa^2}+\beta'\left(1+\frac{\theta'^2}{\kappa^2}\right)\cos\theta\quad(\tau=0\text{ if }\kappa=0)
$$

- $\mathbf t=(\sin\theta\cos\beta,\ \sin\theta\sin\beta,\ \cos\theta)$ and $\mathbf h=(\cos\theta\cos\beta,\ \cos\theta\sin\beta,\ -\sin\theta)$, in the north–east–down frame.
- $\mathbf n=\mathbf t'/\kappa$, or $\mathbf h$ where $\kappa=0$. Its vertical component is $n_z=-\theta'\sin\theta/\kappa$, and that of the binormal is $b_z=\beta'\sin^2\theta/\kappa$.
- The tool-face angle is $\alpha=\operatorname{sgn}\left((\mathbf h\times\mathbf n)\cdot\mathbf t\right)\arccos(\mathbf h\cdot\mathbf n)$.

**Pre-stress loads.** These are the static equilibrium loads of a string following a curved path, with the torque $M$:

$$
q^n_i=\kappa_i\left(T_i-\tau_iM_i\right)-(EI)_i\kappa''_i+(EI)_i\kappa_i\tau_i^2
$$

$$
q^b_i=\kappa_iM'_i+\kappa'_iM_i-2(EI)_i\kappa'_i\tau_i-(EI)_i\kappa_i\tau'_i
$$

$$
F^n_i=\tfrac12\left(q^n_{i-1}+q^n_i+w_{i-1}\left(n_{z,i-1}+n_{z,i}\right)\right)L_{i-1},\qquad F^b_i=\tfrac12\left(q^b_{i-1}+q^b_i+w_{i-1}\left(b_{z,i-1}+b_{z,i}\right)\right)L_{i-1},\qquad F^n_0=F^b_0=0
$$

The buoyant weight $w_{i-1}$ is that of element $i-1$, constant over it.

### 2.6 Wall contact and friction

**Contact.** The radial clearance is $c_i=R_{hole}(i)-R_{o,i}$, from the casing and open-hole sections at the node's reference MD (`SimulatorWellbore.cs`). The wall is a penalty spring and dashpot that pushes the node towards the axis, $-F^c(\cos\psi,\sin\psi)$:

$$
F^c_i=H(r_i-c_i)\left[k_w(r_i-c_i)+c_w\dot r_i\right],\qquad \dot r=\dot X\cos\psi+\dot Y\sin\psi,\qquad k_w=5\times10^7\ \text{N/m},\quad c_w=5\times10^4\ \text{N·s/m}
$$

**Friction.** While in contact, the contact point slips with the lateral velocity, the surface speed of the rotation, and the axial velocity:

$$
\mathbf v_s=\left(\dot X_i-R_{o,i}\,\omega_i\sin\psi_i,\ \ \dot Y_i+R_{o,i}\,\omega_i\cos\psi_i,\ \ \dot z_i\right),\qquad
\hat{\mathbf v}=\frac{\mathbf v_s}{\lvert\mathbf v_s\rvert+10^{-8}}
$$

$$
\mathbf F^\mu=\begin{cases}-\lvert\mathbf S\cdot\hat{\mathbf v}\rvert\,\hat{\mathbf v}, & \lvert\mathbf v_s\rvert<10^{-6}\ \text{and}\ \lvert\mathbf S\cdot\hat{\mathbf v}\rvert<\mu_sF^c\quad\text{(stick)}\\[4pt]-\mu_k\lvert F^c\rvert\,\hat{\mathbf v}, & \text{otherwise (slip)}\end{cases}
$$

- $\mathbf S$ is the sum of the other forces on the node. Its lateral part is all the forces above; its axial part is $m_i$ times the axial acceleration without friction.
- The lateral components enter the lateral equations.
- The axial component $F^\mu_z$ and the torque $\Gamma^\mu_i=R_{o,i}\left(F^\mu_X\sin\psi_i-F^\mu_Y\cos\psi_i\right)$ return to the axial–torsional nodes. For forward rotation, $\Gamma^\mu=R_o\mu_kF^c$.
- Axial and tangential slip share one Coulomb cone, so rotation reduces axial drag, the basic effect of torque-and-drag. The same friction drives backward whirl.
- The coefficients come from the configuration: $\mu_s=0.3$ and $\mu_k=0.2$ by default. Each outer step, $\mu_s$ is set to $\mu_k+\Delta\mu$, with $\Delta\mu$ the set point `DifferenceStaticKineticFriction` (default 0).

### 2.7 Bit–rock interaction

**Detournay-type model** (default, `BitRockModels/Detournay.cs`). It applies only while the bit is on bottom, that is, while it is within `BitOnBottomTolerance` (1 mm) of the deepest point reached so far. The hole depth follows the bit. With bit radius $R$, bit angular velocity $\omega$, intrinsic specific energy $\epsilon$ (`RockStrengthEpsilon`, 100 MPa) and the regularised sign $s(\omega)=\omega/\sqrt{\omega^2+\omega_r^2}$, $\omega_r=2\pi\cdot0.2$ rad/s:

$$
d=N\max(l_4,0),\qquad W_c=\zeta\epsilon Rd,\qquad \Gamma_c=\tfrac12\epsilon R^2d\,s(\omega),\qquad
\Gamma_f=\tfrac12\left(1+e^{-\mu\omega/2\pi}\right)\gamma\mu\frac R2W_f
$$

$$
W_f=\begin{cases}Rl\sigma, & \dot z_{bit}>10^{-4}\ \text{m/s}\quad\text{(the bit moves into the rock: the wear flats slide)}\\ \min\left(Rl\sigma,\ \max\left(F_{bit}-W_c,0\right)\right), & \text{otherwise}\end{cases}
$$

$$
\mathrm{TOB}=\begin{cases}\min\left(\Gamma^{el}_{bit},\ \Gamma_c+\Gamma_f\right), & \omega<0.1\quad\text{(the bit holds while the elastic torque is below the resistance)}\\ \Gamma_c+\Gamma_f, & \text{otherwise}\end{cases}
\qquad \mathrm{WOB}=W_c+W_f
$$

- **Constants:** $N=5$ blades, wear-flat length $l=5$ mm, contact stress $\sigma=60$ MPa, $\mu=0.9$, $\zeta=0.8$, $\gamma=1$.
- **Contact force.** $F_{bit}$ is the net axial force of the string on the bit node (elastic, damping and wall friction; `BitInternalForces.AxialForceSum`). Below $W_c+Rl\sigma$ the wear flats hold the bit where it is, and a bit that is not pressed is not pushed off bottom. Above it, the bit moves in and the depth of cut grows until $W_c$ takes the excess: the rate of penetration follows from the weight on bit. For an 8½-in bit, $Rl\sigma\approx32$ kN.
- **WOB** acts on the bit node (section 2.3), and TOB on its rotation.
- **Depth of cut.** Each blade's depth of cut $l(x,t)$, over one blade passage $x\in[0,1]$, obeys $l_t+\frac{\omega N}{2\pi}l_x=\dot z_{bit}$. It is carried by five upwind cells, with $l_{-1}=0$ and $\Delta x_l=0.2$; at constant $\omega$ and $\dot z_{bit}$, $l_4\to2\pi\dot z_{bit}/(N\omega)$:

$$
l_q\leftarrow l_q-\Delta t\left[\frac{\max(\omega,0)\,N}{2\pi\,\Delta x_l}\left(l_q-l_{q-1}\right)-\dot z_{bit}\right]
$$

- **Off bottom.** TOB = WOB = 0, unless the `Sticking` set point holds the bit or `BottomExtraSideForce` adds a friction (`IBitRock.ManageStickingOnBottom`).

**MSE model** (`BitRockModels/MSE.cs`). The alternative. Its depth-of-cut filter weight `AlphaROP` is never assigned, so as coded it returns zero forces.

**Mud motor.** It is optional (`UseMudMotor`), off by default and never enabled by the service. In mode `TwoWay` the motor law of the hydraulics replaces its speed–torque curve (section 4).

### 2.8 Top drive and drawworks

`TopdriveController.cs`. The set points apply once per outer step.
- **Axial.** The top of the string follows the set point `TopOfStringVelocity`, $\dot z_{td}=v_{td}$, after a start-up time. It acts through the virtual element of section 2.3.
- **Speed set point.** It follows `SurfaceRPM` (in rad/s) through a first-order lag with a time constant of 0.5 s:

$$
\omega_{sp}\leftarrow\omega_{sp}+2\Delta t_o\left(\omega_{target}-\omega_{sp}\right)
$$

- **Controllers.** Let $e=\omega_{sp}-\omega_{td}$ and $Z=J_0\sqrt{G_0\rho_0}$, the torsional impedance of the top element:
  - **stiff PI** (type 1, the default): $\Gamma_m=K_pe+K_i\int e\,dt$, with $K_p=K_{p,stiff}Z$ and $K_i=K_{i,stiff}I_{td}$;
  - **tuned PI** ("soft torque/speed", type 2): $I_c=K_{i,soft}I_{td}$, $K_p=K_{p,soft}Z$, $K_i=(2\pi f)^2(I_{td}-I_c)$, and $\Gamma_m=K_pe+K_i\int e\,dt+I_c\,\Delta\omega_{td}/\Delta t_o$;
  - **ZTorque** (type 3): the speed error is reduced by a band-pass estimate of the pipe torque, $e=\omega_{sp}-\hat\omega_{td}-k_t\hat\Gamma/Z$. $\hat\Gamma$ filters $\Gamma_{VFD}-c_II_{td}\hat\alpha_{td}$, the motor torque minus the inertia torque.
- **Limits.** $\Gamma_m$ is clamped to $[0,\Gamma_{max}]$, with $\Gamma_{max}=60$ kN·m.

### 2.9 Time integration

**Steps.** The outer step is $\Delta t_o=0.01$ s (`Configuration.TimeStep`). The set points, the controller, the pre-stress and the hydraulics are updated once per outer step. The mechanics advances in $N_{in}$ inner steps:

$$
N_{in}=\max\left(\left\lceil\frac{\Delta t_o}{10^{-4}\ \text{s}}\right\rceil,\ \left\lceil\frac{\Delta t_o}{\Delta t_l}\right\rceil\right),\qquad \Delta t_l=\frac{\Delta x_l}{10\,\omega_{surf,0}},\qquad \Delta t=\frac{\Delta t_o}{N_{in}}
$$

So $\Delta t=10^{-4}$ s unless the first surface speed set point exceeds 200 rad/s.

**Suggested time step** (`SimulationParameters.SuggestedInnerLoopTimeStep`). The explicit integrators are stable for $\omega_{max}\Delta t<2$. The bound $\omega^2\le 2\sum k/m$ at each node (Gershgorin), with the stiffnesses of the elements on either side and half their masses, over the lateral, axial and torsional systems, gives the suggestion $\Delta t_s=2/\omega_{max}$. It leaves out the fluid added mass and the tension and pressure stiffnesses. It does not change $\Delta t$: the service logs a warning when $\Delta t>\Delta t_s$.

**Integrators** (`NumericalIntegrationMethods/`, chosen by `ContextualData.SolverType`):
- **explicit Euler** (the default), for every degree of freedom:

$$
\varphi^{n+1}=\varphi^n+\Delta t\,\omega^n,\qquad \omega^{n+1}=\omega^n+\Delta t\,\dot\omega^n
$$

- **position Verlet**, whose velocity is the central difference at $t_n$:

$$
x^{n+1}=2x^n-x^{n-1}+\Delta t^2a^n,\qquad v^n=\frac{x^{n+1}-x^{n-1}}{2\Delta t}
$$

### 2.10 Initial state and outputs

**Initial state.**
- All displacements and rates are zero, and there is no static equilibrium solve.
- The top drive starts at the first speed set point, against a string at rest.
- The lateral nodes start on the hole axis and settle on the wall under the pre-stress.

**Outputs** (`DataModel/Output.cs`), once per outer step:
- the surface and bit speeds (rad/s), the bit velocity, WOB and TOB;
- profiles along the string: tension, torque, side force ($F^c$), bending moment, radial displacement and whirl;
- the quantities at a virtual downhole sensor;
- the stick-slip index over a moving window of `SSIWindowSize` (20 s):

$$
\mathrm{SSI}=\frac{\max\omega_{bit}-\min\omega_{bit}}{2\,\overline{\omega_{bit}}}
$$

### 2.11 Notes on the implementation

The equations above are those of the code. Reading the code showed the following departures from the standard formulation.

**Corrected** (commit `bdbd6ff`, on branch `hydraulics-stage-6-7`). `SimulatorTest/MechanicsCorrectionTests.cs` checks each correction against physics that does not depend on the code; each of its tests fails on the code before the commit.

1. **Sign of the bit torque.** It was $+\Gamma_{bit}$. With that sign, a bit held by the stick condition (TOB equal to the elastic torque) received twice the elastic torque.
2. **Bending stiffness.** It was $\pi^3EI/L$, in N·m. It is now $\pi^4EI/(2L^3)$, in N/m like the geometric term: the stiffness of the half-sine shape behind $\gamma=\pi^2/(2L)$ (commit `bdbd6ff` had $\pi^3EI/L^3$; changed to the half-sine value on main in `35f2939`).
3. **Second moment of area.** The pre-stress loads and the bending-moment output used the polar moment $J=2I$ for $EI$. The FE model has used $EI$ too since main's `2ee399f`.
4. **Static tension.**
   - The increments $\tfrac12(\sigma'_k+\sigma'_{k-1})$ were divided by the element length instead of multiplied, with reversed indices.
   - $\sigma'$ was computed from the previous buoyant weight, so it was zero until the first update (1 m of bit travel or a new element).
5. **Second derivative.** On a non-uniform grid (`Utilities.ComputeSecondDerivative`), the weights of the two neighbours were swapped and the factor 2 was missing. This halved $\kappa''$, $\theta''$ and $\beta''$. The uniform version had a wrong last value.
6. **Static pressures.**
   - $p_s$ and $p_a$ were integrated along MD, $dp/ds=\rho g$, and each node took the value of the node above.
   - The hydrostatic parts followed TVD with the same lag, and left out the top and bit nodes.
   - The Runge–Kutta–Fehlberg integrator took a first step of 10 m even over shorter elements.
   - In a deviated well, $p-p^h$ was therefore far from the surface pressure.
7. **Outer area.**
   - It was $A_o=A-A_{in}$, with $A$ the steel area `CrossSectionArea`, instead of $\pi d_o^2/4=A+A_{in}$.
   - The tool-joint outer area of the inactive elements was $\pi(D^2-d^2)/4$, not $\pi D^2/4$ as for the active ones.

**Corrected** (main `133b76e`): the bit–rock interaction (`SimulatorTest/BitRockTests.cs`).

- **Weight on bit.** It was computed but acted on no node (in either model), so the rock did not resist the bit: lowered, the bit followed the top of the string. It now acts on the bit node.
- **Detournay.**
  - The angular velocity was divided by the bit radius.
  - The cutting forces used the regularisation $2\pi\cdot0.2$ in place of $\epsilon$, so $W_c$ was about $10^8$ times too small and the model was a friction model.
  - The cutting torque used $s(\omega)$ from the previous call, squared.
  - The depth of cut was advected at $\omega N\Delta x_l/2\pi$ instead of $\omega N/(2\pi\Delta x_l)$.
- **Contact force.** The constant $Rl\sigma$ pushed a bit that was not pressed off bottom; it is now a reaction while the bit does not move in (formula above).
- **On bottom.** The bit had to be strictly deeper than the deepest point reached, so any axial vibration took it off bottom; there is now a 1 mm tolerance.

**Corrected** (2026-12-18, with stages 9 and 10 of the hydraulic plan, not committed; `SimulatorTest/MechanicsCorrectionTests.cs`).

- **Stator of the mud motor.** The speed–torque curve took the stator speed from the lateral whirl rate of the last node, which swings by hundreds of rad/s (and is set to $10^6$ on the hole axis). The stator is the motor housing: it now turns with the last axial–torsional node, $\omega_{N_a-1}$. Off bottom without load, the rotor turns at $\omega_0$ relative to it.
- **Node on the hole axis.** The direction of a lateral node was taken as undefined only when $\operatorname{atan2}(Y,X)=0$, but $\operatorname{atan2}(\pm0,-0)=\pm\pi$: a node exactly on the axis with a coordinate of $-0$ gave $\cos=0/0$, and a string at rest without rotation failed at its first step. The test is now on the radius.

**Corrected** (stage S of the hydraulic plan, on branch `hydraulics-stage-6-7`; `SimulatorTest/StaticForceBalanceTests.cs`).

10. **Pressure forces at the diameter changes.** The static tension added a local pressure-area force at every node, $F^{ax}_{\Delta d,i}=A_{o,i}p^h_{a,i}-A_{tjo,i-1}p^h_{a,i-1}-A_{in,i}p^h_{s,i}+A_{tji,i-1}p^h_{s,i-1}$, and the normal pre-stress a shoulder force $F^n_{\Delta d,i}$. The buoyant weight already holds these pressures, so they were counted twice. In the test well the lower drill pipe was at about $-0.45$ MN off bottom, and the node above the bit at $+0.7$ MN. Both forces are removed; the explicit method (`UseBuoyancyFactor = false`) already set them to zero.
11. **Frozen pressure profile.** $p_s$ and $p_a$ were computed once, at construction, while $p^h$ followed the nodes. They are now integrated again with the hydrostatic parts, so $p-p^h$ stays the surface pressure after a new element.
- **Weight of the bottom element in the pre-stress.** $q^n_i$ and $q^b_i$ took $w_i$, the weight of the element below node $i$, which is zero at the bit node: the bottom element carried half its weight, and each segment mixed the weights of two elements. Each segment now takes the weight of its own element.
- **String above the datum.** The elements above MD 0 were buoyed with the surface density, as if submerged (3.7 kN for 65 m of drill pipe). They are now in air.

**Not changed.**

8. **Static friction.** The configured $\mu_s$ is replaced by $\mu_k+\Delta\mu$ every outer step, so $\mu_s=\mu_k$ unless the set point gives a difference.
9. **Lateral ends.** They are free; the comments in the code say pinned.
12. **Stick condition.** Setting TOB to the elastic torque cancels only the elastic coupling. The stiffness-proportional damping $b_\varphi g_{N_a-2}(\omega_{N_a-2}-\omega_{N_a-1})$ still couples the held bit to the node above, so the bit does not stay at rest while the string above it turns.
13. **Sensor and sleeve positions.** `IndexSensor` is the node whose MD from the surface is closest to `SensorDistanceFromBit`, a distance from the bit; `SleeveIndexPosition` is built the same way. `Output.SensorTension` reads `State.Tension[IndexSensor]`, while node $i$ is at `Tension[i+1]`. In the test well the "63 m from the bit" sensor is near the top and reads the hookload.
14. **Poisson term at the surface.** $p-p^h$ is the absolute surface pressure, so a column open to the atmosphere adds $(1-2\nu)(A_o-A_{in})\cdot1$ bar to $T^s$: 1.4 kN across the 8½-in. bit and stabiliser. A gauge pressure would make it zero.
15. **Explicit buoyancy method.** With `UseBuoyancyFactor = false`, the tool joints are added over `ToolJointLength` per element on top of the length-averaged areas, which already hold them when the parts list the tool joints.

## 3. Hydraulic model

The transient hydraulic model computes pressures, velocities and densities in the circulation system:
- the drill-string interior from the pump;
- the bit nozzles;
- the annulus up to the wellhead;
- the open hole below the bit.

It follows the method of characteristics of Cayeux [2] for weakly compressible liquids, in one dimension along each conduit: one liquid, or several carried with the flow without slip (section 3.11), at the geothermal temperature or at a temperature carried with the fluid (section 3.12).
- The code is in `Simulator/Hydraulics/`, and the paths in this section are relative to it.
- `HydraulicModel.cs` is the facade that `Solver` calls.

### 3.1 Conventions

- **Abscissa.** $s$ runs along each conduit from its inlet ($s=0$) to its outlet ($s=L$):
  - string interior: $s=\mathrm{MD}-\mathrm{MD}_{top}$, downwards;
  - annulus: $s=\mathrm{MD}_{bottom}-\mathrm{MD}$, upwards;
  - open hole: $s=\mathrm{MD}-\mathrm{MD}_{bit}$, downwards.
- **Velocity.** $u$ is the mean velocity, positive towards $+s$. Normal circulation is therefore positive in both the string and the annulus.
- **Gravity.** $z$ is the true vertical depth, positive downwards, and gravity enters as $\rho g\,dz/ds$.
- **Pressure.** Pressures are absolute, with $p_{atm}=101\,325$ Pa.
- **Rates.** An external rate is positive into its node. A link rate is positive from its first node to its second.

### 3.2 Governing equations

Mass conservation, $\partial_t(\rho A)+\partial_s(\rho A u)=0$, is written with $\rho=\rho(p,T)$ as a pressure equation:

$$
\frac{Dp}{Dt}+\rho c^2\frac{\partial u}{\partial s}=c^2 s_1^*,
\qquad s_1^*=s_1-\frac{\partial\rho}{\partial T}\frac{DT}{Dt},
\qquad \frac{1}{c^2}=\left(\frac{\partial\rho}{\partial p}\right)_T
$$

The momentum balance is:

$$
\rho\frac{Du}{Dt}+\frac{\partial p}{\partial s}=\rho g\frac{dz}{ds}-F_w+f_{fr},
\qquad \frac{D}{Dt}=\frac{\partial}{\partial t}+u\frac{\partial}{\partial s}
$$

The terms:
- $F_w$ is the wall friction force per unit volume, positive when it drags the fluid towards $-s$ (section 3.6).
- $f_{fr}$ is the inertial force of the pipe frame. It exists only in a string interior that moves with the pipe (section 3.10).
- $s_1$ is the mass source of a changing geometry, the volume displaced by the moving string (section 3.10). It is zero in a fixed conduit.
- The fluid takes the formation temperature at once (section 3.5), so $DT/Dt=u\,(dT/dz)(dz/ds)$. The thermal term is the expansion of mud carried through the geothermal gradient.
- $c$ is the isothermal sound speed of the liquid in a rigid conduit; pipe-wall elasticity is not included.

### 3.3 Method of characteristics

The system is hyperbolic with characteristic speeds $ds/dt=u\pm c$. Along each characteristic the two equations combine into an ordinary differential equation:

$$
\frac{du}{dt}\pm\frac{1}{\rho c}\frac{dp}{dt}=\frac{1}{\rho}\left(\rho g\frac{dz}{ds}-F_w+f_{fr}\pm c\,s_1^*\right)
\quad\text{along}\quad \frac{ds}{dt}=u\pm c
$$

**Discretisation** (`Network/ConduitBranch.cs`). Each grid point P at $t^{n+1}$ is reached by:
- a $C^+$ characteristic from its foot A in the interval upstream;
- a $C^-$ characteristic from its foot B in the interval downstream.

The coefficients are frozen at the feet, so the scheme is explicit and first order in time. With $Z=\rho c$ and $Y=1/Z$:

$$
u_P=C^+-Y^+p_P,\qquad
C^+=u_A+\frac{p_A}{Z_A}+\frac{\Delta t}{\rho_A}\left[\frac{H_j}{\Delta s_j}+c_A\left(s^*_{1,A}+\bar s_{1,j}\right)+f_{fr,A}-F_{w,A}\right]
$$

$$
u_P=C^-+Y^-p_P,\qquad
C^-=u_B-\frac{p_B}{Z_B}+\frac{\Delta t}{\rho_B}\left[\frac{H_j}{\Delta s_j}-c_B\left(s^*_{1,B}+\bar s_{1,j}\right)+f_{fr,B}-F_{w,B}\right]
$$

$j$ is the interval that holds the foot, and $\bar s_{1,j}$ its volume source (section 3.10). At an interior point the two relations give:

$$
p_P=\frac{C^+-C^-}{Y^++Y^-},\qquad u_P=C^+-Y^+p_P
$$

**Gravity** is well balanced. $H_j$ is one fourth-order Runge–Kutta step of $dp=\rho(p,T)\,g\,dz$ across interval $j$, so a fluid at rest stays exactly at rest.

**Friction** is taken explicitly at the foot. A semi-implicit variant, which linearises $F_w$ at P, exists for tests.

**Feet of the characteristics** (`Numerics/CharacteristicFoot.cs`). The characteristic speed is taken as linear over the interval, from $\sigma_P$ at P to $\sigma_N$ at the neighbouring point. The foot lies a fraction $\theta$ of the interval away from P:

$$
\theta=\frac{\Delta t\,\sigma_P}{\Delta s-\Delta t\,(\sigma_N-\sigma_P)},\qquad 0\le\theta\le1
$$

The state at the foot is interpolated linearly. $\theta>1$ violates the CFL condition and is rejected. Linear interpolation damps waves when the Courant number is below 1, at first order in $\Delta s$. A remark in the code puts the loss at less than 5 % for a 1 Hz wave over 5 km at a Courant number of 0.95.

**Grid and time step** (`Network/HydraulicTimeStepping.cs`, `Network/CirculationSystem.cs`).
- Each conduit is cut into chunks where its sound speed varies by more than 5 %.
- Each chunk gets a uniform grid with a target Courant number $Cr=0.95$ at its largest sound speed $c_{ref}$:

$$
\Delta s_{min}=\frac{c_{ref}\,\Delta t_h}{Cr},\qquad N=\max\left(2,\left\lfloor\frac{L}{\Delta s_{min}}\right\rfloor\right),\qquad \Delta s=\frac{L}{N}\ge\Delta s_{min}
$$

The hydraulic step $\Delta t_h$ starts as the outer step of the simulator.
- If `Config.HydraulicGridLength` $L_g>0$ and the grid is coarser, the system is rebuilt with $\Delta t_h=\Delta t_{outer}/\lceil\Delta s_{max}/L_g\rceil$.
- At run time each outer step is split into sub-steps that respect $\Delta t\le Cr\,\min_j\Delta s_j/\max(|u|+c)$.

**Area jumps.** Where the cross-section changes inside a branch, a grid point carries two velocities, $u_L$ and $u_R$. This happens on the wellbore grid of section 3.10. The pressure stays continuous and the flux balances, $A_Lu_L=A_Ru_R$:

$$
p_P=\frac{A_LC^+-A_RC^-}{A_LY^++A_RY^-},\qquad u_L=C^+-Y^+p_P,\qquad u_R=C^-+Y^-p_P
$$

There is no loss at an area change. Expansion and contraction losses of tool joints are distributed instead (section 3.6).

### 3.4 Nodes, links and lumped elements

**Nodes** join branch ends, links and external rates. All the ends at a node share its pressure. Let $\mathcal O$ be the branches whose outlet is at the node and $\mathcal I$ those whose inlet is there. The node's mass balance over a step is then:

$$
\sum_{b\in\mathcal O}\omega_b\left(C_b^+-Y_b^+p\right)-\sum_{b\in\mathcal I}\omega_b\left(C_b^-+Y_b^-p\right)
+\sum\dot m_{in}-\sum\dot m_{out}+\dot m_{ext}
=\frac{\rho(p)\,V^{n+1}-\rho^nV^n}{\Delta t}
$$

$\omega_b=\rho_{end}A_{end}$ converts an end velocity into a mass rate, and $V$ is the node's storage volume. A single node is solved by a fixed point on $p$. Nodes joined by links form a cluster (`Network/NodeClusterSolver.cs`). A cluster is solved by Newton's method, with the step limited to keep the pressures positive and halved when the residual grows. Near zero flow through a link with a quadratic law, such as the bit nozzles, Newton's method on the pressures swings from one side of the root to the other (on $\sqrt{|\Delta p|}$ a Newton step is $-2\Delta p$). When a step turns back against the previous one with more than half its length, half of it is taken.

**Links** (`Network/HydraulicLink.cs`) are quasi-steady and have no inertia. A link carries the rate of its element at the two node pressures, corrected for the head between them:

$$
\dot m=\dot m_{el}\left(p_1+\bar\rho\,g\,(z_2-z_1),\;p_2\right)
$$

**Lumped elements** (`Network/LumpedElements/`):
- **Bit nozzles** (`Orifice`): the orifice law with discharge coefficient $C_d$ (`Config.BitNozzleDischargeCoefficient`, default 0.95) and total flow area $A$. It is regularised near zero flow with $\dot m_\varepsilon=\rho A\,v_\varepsilon$, $v_\varepsilon=0.05$ m/s:

$$
\Delta p=\frac{\dot m\sqrt{\dot m^2+\dot m_\varepsilon^2}}{2\rho C_d^2A^2}
$$

  For $\lvert\dot m\rvert\gg\dot m_\varepsilon$ this is the usual $\dot m=C_dA\sqrt{2\rho\,\Delta p}$.
- **Float valve** (`CheckValve`). It is optional: `Configuration.HydraulicBitFloatValve`, off by default and not set by the service. It multiplies the nozzle law by $g(\dot m)$. In forward flow $g=1$. In reverse flow $g=1+(K-1)(3t^2-2t^3)$, with $t=\min(-\dot m/\dot m_\varepsilon,1)$ and $K=10^6$. A cracking pressure $p_c$ (`Configuration.HydraulicFloatValveCrackingPressure`, 0 by default) adds $p_c\,h(\dot m/\dot m_\varepsilon)$ to the forward law, with $h$ the smoothstep from 0 to 1: the valve stays nearly shut below $p_c$ and passes the nozzle flow of $\Delta p-p_c$ above it.
- **Mud motor** (`PositiveDisplacementMotor`, mode `TwoWay` with `UseMudMotor`; derivation note D4). In series above the nozzles, $Q=V\omega_{rel}+Q_L(\Delta p_m)$ with $Q_L=C_0\Delta p_m+Q_r\,\mathrm{sgn}(\Delta p_m)\lvert\Delta p_m/\Delta p_r\rvert^{\alpha}$, and torque $T=\eta V\Delta p_m$ (`MotorCharacteristics`). The law is calibrated on the speed–torque curve of section 2.7 at the nominal flow, $Q_r=V\omega_0$ and $\Delta p_r=T_{max}/(\eta V)$, exact when $C_0=0$; $C_0=f\,Q_r/\Delta p_r$ with $f$ = `Configuration.MudMotorLinearLeakageFraction` (0.05) and $\eta$ = `MudMotorMechanicalEfficiency` (1). During the coupled steps the element takes the law of the mechanics over the step instead (section 4).
- **Bearing leak** (`ParallelElement`): an orifice of area `Configuration.MudMotorBearingLeakArea` (0 by default) in parallel with the nozzles below the motor.
- **Surface lines** (`ToolPressureLoss`): $\Delta p=C\,q(Q)$ between the stand-pipe node and the top of the string, with $C$ = `Configuration.HydraulicSurfaceLineConstant` and a storage volume `HydraulicSurfaceLineVolume` (both 0 by default: no lines).
- **MPD choke** (`Choke`): the orifice law above with $C_d=0.95$ and an area that can change during a run, between the top of the annulus and the outlet; `Configuration.HydraulicChokeArea` (0 by default: no choke).
- **Tools with pressure-loss constants** (`ToolPressureLoss`). With $q(Q)=Q\sqrt{Q^2+Q_\varepsilon^2}$ and $Q_\varepsilon=10^{-4}$ m³/s, for $Q\ge0$:

$$
\Delta p=C_{low}\,q(Q)\ \ (Q\le Q_t),\qquad \Delta p=C_{low}\,q(Q_t)+C_{high}\left(q(Q)-q(Q_t)\right)\ \ (Q>Q_t)
$$

  Reverse flow takes the same law with the sign of $Q$.
- **Short conduit sections** (`ConduitFrictionElement`): sections too short for a grid of their own (section 3.10) keep the friction of their cross-section, $\Delta p=L\,F_w\left(\dot m/(\rho A)\right)$. A run of several short sections is one `SeriesElement`, whose losses add.

### 3.5 Boundary conditions and fluid properties

**Pump.** A mass rate $\dot m=\rho_sQ$ at the top of the string. $Q$ is `SetPoints.FlowRate` at pump-suction conditions, and $\rho_s=\rho(p_{atm},T_{fluid})$. When the set point changes, the rate ramps linearly over `Config.HydraulicPumpRampTime` (default 5 s).

**Outlet.** A pressure at the top of the annulus, ramped over the same time:

$$
p_{out}=\max\left(p_{wh}+p_{bp},\;p_v\right)
$$

$p_{wh}$ is the wellhead pressure, or $p_{atm}$; $p_{bp}$ is `SetPoints.SurfaceBackPressure`.

**Back-pressure pump.** With a choke, a mass rate into the top of the annulus, upstream of the choke: `Configuration.HydraulicBackPressurePumpRate` at suction conditions, ramped like the pump; `HydraulicModel.SetBackPressurePumpRate` changes it during a run.

**Bottom of the open hole.** A closed end.

**Density** (`SubModels/Pvt/PolynomialPvt.cs`). The polynomial law of the drilling fluid, with $T$ in K and $p$ in Pa:

$$
\rho(p,T)=A+BT+(C+DT)\,p+(E+FT)\,p^2,\qquad c=\left(\frac{\partial\rho}{\partial p}\right)^{-1/2}
$$

- The coefficients come from the drilling-fluid description (`DrillingFluidPvt`), or are default values from SPE/IADC 204084-MS.
- A guard keeps $\partial\rho/\partial p\ge 1/c_{max}^2$, with $c_{max}=3000$ m/s, outside the fitted range.

**Temperature** (`SubModels/Thermal/FrozenGeothermalTemperature.cs`). The fluid takes the formation temperature $T(z)$ at once, piecewise linear through the geothermal data. Without data it is $T_{fluid}+0.03\,z$ K. With `Configuration.HydraulicTransientTemperature` this is only the start and the undisturbed rock: section 3.12 carries the temperature with the fluid.

**Rheology** (`Config.HydraulicRheologyModel`). Either a Newtonian viscosity (`Config.HydraulicViscosity`, default 0.02 Pa·s) or rheometer fits.
- The fits are Bingham, power-law, Herschel–Bulkley, Robertson–Stiff or Quemada laws, fitted by least squares to each flow curve of the drilling-fluid description at its own pressure and temperature.
- The wall stress is computed with the neighbouring fits at the same velocity, then interpolated linearly in temperature and pressure.
- A simulation without flow curves is rejected. A Quemada fit needs at least four shear rates per flow curve, and a Herschel–Bulkley or Robertson–Stiff fit three.
- A fitted Quemada law normally has no yield stress: below the lowest measured shear rate it lets the mud creep, where the Herschel–Bulkley and Robertson–Stiff fits give a yield stress.

### 3.6 Wall friction

The friction force per unit volume collects the stresses on the two walls and a distributed minor loss:

$$
F_w=\frac{\tau_iP_i+\tau_oP_o}{A}+\frac12K_d\,\rho\,u\lvert u\rvert
$$

- $P_i=\pi D_i$ and $P_o=\pi D_o$ are the perimeters of the string and of the hole or casing; $A$ is the flow area. In a pipe, $D_i=0$.
- $D_h=D_o-D_i$ is the hydraulic diameter of an annulus.
- The flow keeps a radial gap of at least 12.7 mm.
- The walls may move with velocities $V_i$ (the string surface) and $V_o=0$, so the stresses depend on the velocity relative to the walls. The string moves only in modes `OneWay` and `TwoWay` (section 3.10), which gives clinging, surge and swab.

**Newtonian fluid** (`SubModels/WallFriction/NewtonianWallFriction.cs`). The Reynolds number uses the mean wall velocity and the effective diameter of Reed and Pilehvari for $n=1$, $D_{eff}=D$ in a pipe and $\tfrac23D_h$ in an annulus:

$$
Re=\frac{\rho\,\lvert u-\bar V\rvert\,D_{eff}}{\mu},\qquad \bar V=\frac{D_iV_i+D_oV_o}{D_i+D_o}
$$

- **Laminar pipe:** $\tau_o=8\mu\,(u-V_o)/D$.
- **Laminar annulus:** the exact Couette–Poiseuille solution between radii $a=D_i/2$ and $b=D_o/2$, with $\Lambda=\ln(b/a)$ and the frictional pressure gradient $G$:

$$
u(r)=V_o+(V_i-V_o)\frac{\ln(b/r)}{\Lambda}+\frac{G}{4\mu}\left[b^2-r^2-(b^2-a^2)\frac{\ln(b/r)}{\Lambda}\right]
$$

  $G$ follows from the mean velocity $u$. The stresses are $\tau_i=\mu\,u'(a)$ and $\tau_o=-\mu\,u'(b)$.
- **Friction factor:** the Fanning factor $f$ of Reed and Pilehvari for $n=1$ (below) with the relative roughness $\varepsilon/D_{eff}$, and $f_L=16/Re$. The flow is laminar while $f\,Re\le16.1$ ($Re\le2100$ in a pipe).
- **Stresses:** with $w=1-(f_L/f)^{12}$ the turbulent share of the blend and $s=u-V$ the slip at each wall,

$$
\tau_o=(1-w)\frac{f}{f_L}\tau_{o,lam}+w\,\frac f2\rho\,s_o\lvert s_o\rvert,\qquad
\tau_i=(1-w)\frac{f}{f_L}\tau_{i,lam}+w\,\frac f2\rho\,s_i\lvert s_i\rvert
$$

  Laminar flow ($f=f_L$) keeps the exact stresses above. With the walls at rest, the friction in a pipe is $f\rho u^2/2$ at every Reynolds number. In turbulent flow ($w\to1$) each wall drags the fluid at its own relative velocity.

**Generalised Newtonian fluids** (`SubModels/WallFriction/GeneralizedNewtonianWallFriction.cs`). The laws come from the package `OSDC.DotnetLibraries.Drilling.Rheology`, with its method of Reed and Pilehvari (`ConduitFrictionMethod.ReedPilehvari`). In laminar flow an annulus is treated as a narrow slot of gap $h=(D_o-D_i)/2$, and $v$ is the velocity relative to the walls: $v=u-V_o$ for walls at the same velocity, and the moving string is treated below.
- **Laminar flow:** the Rabinowitsch–Mooney relation between the nominal wall shear rate and the wall stress $\tau_w$:

$$
\frac{8v}{D}=\frac{4}{\tau_w^3}\int_0^{\tau_w}\tau^2\,\dot\gamma(\tau)\,d\tau\ \ \text{(pipe)},\qquad
\frac{12v}{D_h}=\frac{3}{\tau_w^2}\int_0^{\tau_w}\tau\,\dot\gamma(\tau)\,d\tau\ \ \text{(slot)}
$$

  The flow-behaviour index is $n'=d\ln\tau_w/d\ln\dot\gamma_N$. The laminar pressure gradient is $G_L=4\tau_w/D_h$.
- **Reynolds number:** $Re'=8\rho v^2/\tau_w$ in pipes and annuli alike, with $\tau_w$ the laminar wall stress. It treats an annulus as a pipe of the effective diameter $D_{eff}=D_h\,2n'/(2n'+1)$ ($D_{eff}=D\,4n'/(3n'+1)$ in a pipe).
- **Friction factor:** the Fanning factors of Reed and Pilehvari, with $m=\max(n',0.1)$: laminar $f_L=16/Re'$, transitional $f_{Tr}=C(m)\,Re'^2$ with $C=9.4\times10^{-9}/(4.767-2.167\,m)^2$, and turbulent from the Dodge–Metzner correlation with roughness:

$$
\frac{1}{\sqrt{f_T}}=-4\log_{10}\left(0.27\frac{\varepsilon}{D_{eff}}+10^{0.1/m^{1.2}}\left(Re'f_T^{\,1-m/2}\right)^{-1/m^{0.75}}\right)
$$

  They are joined by the Churchill blend $f=\left(f_L^{12}+(f_{Tr}^{-8}+f_T^{-8})^{-3/2}\right)^{1/12}$, so the friction is smooth and never below the laminar one. The flow is laminar while $f\,Re'\le16.1$ and turbulent once $f$ is within 1 % of $f_T$. The turbulence weight is $w=1-(f_L/f)^{12}$, and the pressure gradient $G=2f\rho v^2/D_h$.
- **Wall stresses.** Both walls carry $\tau_w=D_hG/4$, so for walls at rest the total friction is that of the correlations, but its split between the string and the hole is approximate.
- **Moving string.** The friction is first evaluated at $v=u-V_c$, where $k$ is the laminar clinging constant of the annulus:

$$
V_c=V_o+k\,(V_i-V_o),\qquad k=-\frac{1}{2\ln\kappa}-\frac{\kappa^2}{1-\kappa^2},\qquad \kappa=\frac{D_i}{D_o}
$$

  - With no pressure gradient, a string moving at $V$ drags a Newtonian fluid along at the mean velocity $kV$. The laminar rule is therefore exact for a Newtonian fluid, apart from the slot approximation, and an approximation for other fluids.
  - Laminar flow keeps this stress $\tau_c$ on both walls. Otherwise each wall also drags the fluid at its own relative velocity, with $\tau_w(v)$ the stress above at the velocity $v$ and the weight $w_s=\max\left(0,(w-w_0)/(1-w_0)\right)$, where $w$ is the turbulence weight of the flow at $u-V_c$ and $w_0=1-(16/16.1)^{12}\approx0.072$ its value at the start of the transition:

$$
\tau_i=(1-w_s)\,\tau_c+w_s\,\tau_w(u-V_i),\qquad \tau_o=(1-w_s)\,\tau_c+w_s\,\tau_w(u-V_o)
$$

  - The factors for eccentricity and rotation use $Re'$, $n'$ and $w$ of the flow at $u-V_c$.
- **Yield stress at rest** (`Network/ConduitBranch.Yield.cs`), with `Config.HydraulicMudAtRest = Sticks` or `SticksAndGels`. Below 1 cm/s the stress above $\tau_y$ falls linearly to zero. The yield stress itself is a jump, $F_w=F_v(u)+\sum_kJ_k\,\mathrm{sgn}(u-u_k)$, with $J_k=4\tau_y/D_h$ for each piece of a grid interval and $u_k$ the velocity at which its mud sticks: 0 between walls at rest, the clinging velocity of a moving string. Each step, every interval $j$ gets one yield force $R_j=\sum_kJ_k\sigma_k$, $\lvert\sigma_k\rvert\le1$, from its momentum balance with that force at the new level:

$$
\bar\rho\,\frac{u'-\bar u_j}{\Delta t}=\frac{H_j+p_j-p_{j+1}}{\Delta s_j}-\bar F_v-\sum_kJ_k\,\mathrm{sgn}(u'-u_k)
$$

  - The mud sticks when $u'$ is one of the $u_k$. Both characteristics that start in the interval carry $R_j$, so any pressure profile within the yield gradient stays as it is, to round-off, and nothing creeps. The node solves do not change.
  - A lumped passage (`ConduitFrictionElement`) has a dead band: no flow while $\lvert\Delta p\rvert\le4\tau_yL/D_h$. Its walls are at rest.
  - The mud drags the string with the share $\sigma_k$ of the yield stress that acts, and the yield force heats the mud where it flows.
  - Without a yield stress nothing changes, bit for bit. The default, `Config.HydraulicMudAtRest = Creeps` (`GeneralizedNewtonianWallFriction.HoldsYieldStress = false`), is the simpler law, regularised as a whole, with which a mud at rest creeps.
- **Gel strength** (`Network/ConduitBranch.Gel.cs`, `SubModels/Rheology/GelSettings.cs`), with `Config.HydraulicMudAtRest = SticksAndGels`. The gel is a strength $\tau_g$ on top of the yield stress, $J_k=4(\tau_y+\tau_g)/D_h$ in the balance above, and on the string. It acts only where the mud has a yield stress; the rest of the friction does not change. The build-up and break-down are the `GelModel` of the Rheology package, after Bjørkevoll et al. (2003):

$$
\tau_g(t)=C\ln\!\left(1+\frac{t}{t_b}\right)\ \text{at rest},\qquad
\tau_g=\tau_{g,0}\left[\varphi\,e^{-t/t_f}+(1-\varphi)\,e^{-t/t_s}\right]\ \text{in flow}
$$

  - Each grid interval has a fast and a slow part. They move with the mud (first-order upwind) and mix in the nodes by mass. Mud from the pump, the outlet or a lumped passage has no gel.
  - An interval rests while its shear rate, $8\lvert u\rvert/D_h$ plus the surface speed of the string over the gap, is at most 0.1 1/s. Rotation and axial motion of the string therefore break the gel without pumping. The limit is an assumption: the measurements start at 3 1/s, and with a limit of zero the slow bleed-off after a pump stop would keep the gel from forming.
  - $C$ and $t_b$ are fitted to the gel table of the fluid, after subtracting the stress of the flowing mud at 3 rpm. With several temperatures, $\tau_g\propto(T/T_{ref})^b$ (Gandelman et al., 2007), held outside the measured range. `Config.HydraulicGelIgnoreTemperature` turns this off ($b=0$, one fit to all the readings).
  - $\varphi$, $t_f$ and $t_s$ are `HydraulicGelFastFraction`, `HydraulicGelFastBreakTime` and `HydraulicGelSlowBreakTime`. The defaults are rounded from the Laponite fluid in the 2003 paper.
  - Only the drilling fluid gels, in proportion to its volume in a mixture. The lumped passages keep the yield stress without a gel.

**Faster friction for developers** (`SubModels/WallFriction/WallFrictionMethod.cs`). `WallFrictionMethod.Default` selects the method of the generalised Newtonian law; it is not a setting of the simulation, and the Newtonian law always uses Reed and Pilehvari. Set it to `ConduitFrictionMethod.HydraulicDiameter` and rebuild to get the faster friction used up to Rheology 1.2.0:
- **Friction:** the Metzner–Reed number $Re'=8\rho v^2/\tau_w$ in a pipe and $12\rho v^2/\tau_w$ in a slot, the Dodge–Metzner factor with the roughness on $D_h$, Guillot's limits $Re_L=3250-1150\,n'$ and $Re_T=4150-1150\,n'$, and $G=G_L+w\max(0,G_T-G_L)$ with $w$ linear in $Re'$ between them. The walls of a moving string are evaluated separately as soon as $w>0$, and $\mu'=\rho\lvert v\rvert D_h/Re'$.
- It is faster because the turbulent factor, an iterative solve, is only needed above $Re_L$, while the Churchill blend needs it from $Re'\approx1000$. With a mud, the hydraulics took 1.3–1.8 instead of 3.5–3.8 ms per step at 0.01 m³/s, and the whole outer step 10–20 % less (measured December 2026).
- The tests that check one method set it on the law they test, so the test suite passes with either default.

Set it to `ConduitFrictionMethod.ApparentPowerLaw` (Rheology 1.5.0) for the reduced friction of the SimplifiedTransientModel package, written for speed:
- **Friction:** the law becomes a power law $K_a\dot\gamma^n$ through its stress at the wall shear rate of that power law, $\dot\gamma_w=\dot\gamma_N(3n+1)/(4n)$ in a pipe and $\dot\gamma_N(2n+1)/(3n)$ in a slot, so $K_a=K+\tau_y/\dot\gamma_w^n$ for Herschel–Bulkley; Quemada and Robertson–Stiff take $n$ as the local slope of the law. Then the Metzner–Reed $Re'$ with the laminar Darcy factors $64/Re'$ and $96/Re'$, smooth-wall Dodge–Metzner (constant 0.395, three Newton steps; the roughness is not used), and a Darcy factor linear in $Re'$ between Guillot's limits. The laminar flow curve is not used. The weights, the moving walls and $\mu'$ are those of `HydraulicDiameter`.
- A package call costs about 145 ns in turbulent flow, against 400 ns with Reed and Pilehvari.
- With a yield stress the laminar friction is about 10 % lower than with the flow curve, since the stress is taken at the wall shear rate of a power law. In an annulus with $n\le0.5$ the friction can fall as the flow rate rises between the Guillot limits, by up to about 20 % below the laminar friction with $n=0.3$.

**Tool joints.** The expansion and contraction at each joint are spread along the pipe, $K_d=n_j\,K(\sigma)$:

$$
K(\sigma)=\frac{(1-\sigma)^2+\frac12(1-\sigma)}{\sigma^2},\qquad \sigma=\frac{D_o^2-D_j^2}{D_o^2-D_i^2}
$$

$n_j$ is the number of joints per metre and $D_j$ the joint outer diameter. In the string interior, $\sigma$ is the area ratio of the joint bore to the body bore.

**Eccentricity and rotation in the annulus** (`SubModels/AnnularCorrections/`). This applies in modes `OneWay` and `TwoWay` with `Config.HydraulicAnnularCorrection = EccentricityAndRotation`, after Cayeux's thesis [3]. The wall term of an annular piece is multiplied by $C_{rot}\,C_{ecc}$; $K_d$ is not.
- **Inputs:**
  - the eccentricity $e=\min\left(r/((D_o-D_i)/2),1\right)$, with $r=\sqrt{X^2+Y^2}$ the offset of the pipe from the hole axis given by the mechanics;
  - the diameter ratio $\kappa=D_i/D_o$;
  - the angular velocity $\Omega$ of the wetted surface: the sleeve where there is one, otherwise the pipe;
  - $Re'$, $n'$, the turbulence weight $w$ and the apparent viscosity at the wall $\mu'=\tau_w/(8\lvert v\rvert/D_{eff})=\rho\lvert v\rvert D_{eff}/Re'$, all from the friction law.
- **Eccentricity.** Haciislamoglu and Langlinais (laminar) and Haciislamoglu and Cartalos (turbulent), with $n=\mathrm{clamp}(n',0.4,1)$:

$$
C_{ecc,lam}=1-0.072\frac en\kappa^{0.8454}-1.5\,e^2\sqrt n\,\kappa^{0.1852}+0.96\,e^3\sqrt n\,\kappa^{0.2527}
$$

$$
C_{ecc,turb}=1-0.048\frac en\kappa^{0.8454}-\frac23e^2\sqrt n\,\kappa^{0.1852}+0.285\,e^3\sqrt n\,\kappa^{0.2527},
\qquad C_{ecc}=(1-w)\,C_{ecc,lam}+w\,C_{ecc,turb}
$$

- **Rotation.** The fit to full-scale measurements, with the Taylor number held at most at $4.2\times10^5$:

$$
Ta=\frac{D_i(D_o-D_i)^3}{16}\left(\frac{\rho\,\Omega}{2\pi\mu'}\right)^2,\qquad
C_{rot}=1+\max\left(0,\;1.639-\frac{394.63}{Re'}\right)\frac{\sqrt{\min(Ta,\,4.2\times10^5)}}{Re'}
$$

- **Warnings.** A warning is given, once per kind with its depth and time spans (`HydraulicModel.Warnings`, logged by the service), when an input lies outside the range its correlation was fitted on:
  - $e>0.95$;
  - $\kappa$ outside $[0.3,0.9]$;
  - $n'$ outside $[0.4,1]$;
  - $Re'>10^4$ where the turbulent form contributes;
  - $Re'$ outside $[10,2000]$ or $Ta>4.2\times10^5$ for the rotation factor.

  Against the exact laminar Newtonian solution for an eccentric annulus, $C_{ecc}$ is within 2 % for $0.3\le\kappa\le0.7$ and within 6 % at $\kappa=0.9$, for $e\le0.95$.

### 3.7 Column separation

Where the pressure would fall below the vapour pressure $p_v=2.3$ kPa, a vapour cavity opens: the discrete vapour cavity model of Wylie and Streeter. The point is held at $p_v$, its two sides take the velocities of their characteristics, and the cavity volume integrates their difference:

$$
V_{cav}^{n+1}=V_{cav}^n+\frac{\Delta t}{2}\left[\left(A_Ru_R-A_Lu_L\right)^{n+1}+\left(A_Ru_R-A_Lu_L\right)^n\right]
$$

When $V_{cav}$ returns to zero the cavity collapses and the point is liquid again. Nodes hold cavities the same way. This covers, for example, the free fall of the mud in the string after the pumps stop.

### 3.8 Initial state

The initial state is the steady state at the first pump rate $\dot m_0$, marched against the flow from the outlet (`Network/SteadyStateMarch.cs`, `CirculationSystem.InitializeSteadyState`):

$$
\frac{dp}{ds}=\rho(p,T)\,g\frac{dz}{ds}-F_w\left(\frac{\dot m_0}{\rho A}\right)
$$

The march is integrated by fourth-order Runge–Kutta per interval:
- down the annulus;
- across the bit, by the upstream pressure of the nozzle law;
- up the string.

The open hole starts at rest. The convective term is neglected. At $\dot m_0=0$ the state is hydrostatic.

**Surface pressures of the configuration** (`Setup/DrillingSetupEstimator.cs`). The static flow model of the mechanics (section 2.5) takes the pressure inside the top of the string, `ContextualData.SurfacePipePressure`, as its string boundary condition. When that value is not positive (the default), the service estimates it: it builds this hydraulic model for the initial configuration in mode `Uncoupled` and takes the pressure at the top of the string in the steady state above. Both models then start with the same pressure there. A `WellheadPressure` that is not positive is atmospheric. `DrillingSetupEstimator.Estimate` goes further and estimates a whole run from the well and the string: the bit 0.25 m off bottom, the top of the string high enough for the top drive to travel the schedule, the pump rate, rotary speed and rate of penetration by bit size (`DrillingPractice`), with the pump rate lowered until the standpipe pressure stays under the limit of the pumps, and the set points circulate, rotate, tag bottom, drill. The field runner (`FieldRunner/`) uses it.

### 3.9 Outputs

| Output | Definition |
|---|---|
| Stand-pipe pressure | pressure at the pump node: above the surface lines when they are modelled, otherwise at the top of the string interior (`TopOfStringPressure`) |
| Bottom-hole pressure | pressure at the annulus side of the bit, $p_{N2}$ |
| ECD at the bit | $(p_{N2}-p_{atm})/(g\,z_{N2})$ |
| Flow in, flow out | pump and outlet mass rates divided by $\rho_s$: volume rates at suction conditions; the flow out leaves out the back-pressure pump. With several fluids, $\rho_s$ is that of the pumped fluid for the flow in and of the composition at the outlet for the flow out |
| Bit pressure drop | $p_{N1}-p_{N2}-\Delta p_m$: the nozzles and the float valve, without the motor |
| Motor pressure drop and flow | $\Delta p_m$ and the mass rate through the motor (mode `TwoWay` with a motor) |
| Annulus outlet pressure | pressure upstream of the choke; the outlet pressure without one |
| Pit volume change | (mass returned − mass pumped − mass of the back-pressure pump − mass to fill new stands) / $\rho_s$; with several fluids, the sum over the fluids, each at its own $\rho_s$ |
| Fluids (several fluids) | the mass of each fluid in the well, pumped and returned, and its inventory residual; the mass fraction of each fluid along the string and the annulus |
| Profiles | pressure, ECD, velocity and density along the string and the annulus |

### 3.10 Layout of the circulation system, and the moving string

**Static layout** (modes `Off` and `Uncoupled`, `Network/CirculationSystem.cs`):

```
N0 (pump, mass rate) ── string interior (s down) ──► N1 (bit, string side)
N1 ── bit nozzles (orifice, optional float valve) ──► N2 (bit, annulus side)
N2 ── annulus (s up) ──► N3 (outlet, pressure)
N2 ── open hole (s down) ──► hole bottom (closed), or a storage volume at N2 when it is short
```

Optional components (stage 10 of the hydraulic plan) add nodes and links around this layout: the surface lines put a stand-pipe node (the pump) above N0; the choke puts the outlet pressure on a node beyond N3, which then carries the back-pressure pump; the motor and the bearing leak go into the bit link. The circulation sub, the under-reamer, the riser booster line and the choke and kill lines are not modelled: the drill-string data has no component type for the first two, and the wellbore data has no riser or line geometry.

- **Geometry.** It comes from the drill-string components, the casing and hole sizes and the trajectory, at the initial position of the string.
- **Conduits and lumped items.** A section at least $2\Delta s_{min}$ long is a conduit with its own grid. A shorter one becomes a lumped element: a tool with pressure-loss constants, or a `ConduitFrictionElement`.
- **Stand-pipe pressure** is the pressure at N0.

**Moving string** (modes `OneWay` and `TwoWay`, `Network/CirculationSystem.Moving.cs`). The geometry follows the string as the mechanics moves it.
- **String interior.**
  - Its grid points are material points of the pipe. The velocity $w$ is relative to the pipe, which moves with velocity $v$ and acceleration $a$.
  - The frame adds the force $f_{fr}=-\rho\left(a+w\,\partial v/\partial s\right)$.
  - The interval volumes follow the axial strain $\varepsilon$ and Poisson's ratio $\nu$. The sum runs over the parts $\ell_e$ of the reference lengths of the elements in interval $j$:

$$
V_j=A_{i,0}\sum_e\left(1-\nu\varepsilon_e\right)^2\left(1+\varepsilon_e\right)\ell_{e}
$$
- **Wellbore grid.** The annulus and the open hole are one grid, fixed in MD from the outlet to the bottom of the hole. It is split at N2, the grid point nearest to the bit, with a hysteresis of 0.1 interval.
  - Each interval holds the fluid volume $V_j=V_{hole,j}-V_{string,j}$, where the string's closed area also follows the strain, $A_c(1-\nu\varepsilon)^2$.
  - The equivalent area is $A_j=V_j/\Delta s_j$. The change of volume enters the pressure equation as the source

$$
\bar s_{1,j}=-\bar\rho_j^{\,n}\,\frac{V_j^{n+1}-V_j^n}{V_j^{n+1}\,\Delta t}
$$

- **Friction in an interval.** It is the length-weighted sum over the string pieces in it, each with its own geometry, wall velocity, eccentricity and rotation:

$$
F_{w,j}(u)=\frac{1}{\Delta s_j}\sum_k\ell_k\,F_{w,k}\!\left(u\,\frac{A_j}{A_k}\right)
$$

- **Events.** These are handled at the start of a sub-step: a bit crossing (N2 moves), the open hole switching between conduit and storage, the hole deepening (grid points appended), and a new string element (the top conduit regridded; the new part starts steady at the pump rate). Each event books its change of mass $\Delta M_e$.
- **Inventory residual.** It checks the mass balance:

$$
r=M-M^0-\int\dot m_{pump}\,dt-\int\dot m_{out}\,dt-\sum_e\Delta M_e
$$

  It does not close to round-off. Linear interpolation at the feet is not conservative where waves cross area jumps; in the tests it stays at 0.3–0.7 % of the mass displaced.

### 3.11 Several fluids

Several liquids can share the well without slip: a pill, a displacement, a change of mud weight (`SubModels/Composition/`, `Numerics/BatchQueue.cs`, `Network/CompositionTransport.cs`). Fluid 0 is the drilling fluid; the others come from `Configuration.HydraulicAdditionalFluids`, each with its own PVT coefficients. Their rheology is that of the configuration: the Newtonian viscosity, or the fits of each fluid's own flow curves. With a single fluid none of this runs, and the results are the same, bit for bit.

**Mixture.** The composition is the mass fraction $w_k$ of each fluid, $\sum_k w_k=1$, carried unchanged with the flow. The fluids mix ideally, their volumes adding:

$$
\frac{1}{\rho}=\sum_k\frac{w_k}{\rho_k(p,T)},\qquad \rho=\sum_k\alpha_k\rho_k,\qquad \alpha_k=\frac{w_k\,\rho}{\rho_k}
$$

The second form is eq. (18) of [2]. Through $c=(\partial\rho/\partial p)^{-1/2}$ it gives Wood's sound speed, $1/(\rho c^2)=\sum_k\alpha_k/(\rho_kc_k^2)$. A pure composition takes its fluid's law.

**Batches in the conduits.** Each conduit holds its fluid as a sequence of batches from its inlet, each a mass of one composition.
- Over a step, each end gives up or takes in the mass that the network books for it, $\frac{\Delta t}{2}(\dot m^n+\dot m^{n+1})$. The mass of each fluid therefore balances exactly, and a front between two batches is a material surface: it does not diffuse.
- The batches fill the conduit from the inlet, interval by interval, at the density of the mean pressure of each interval, their masses scaled to its volume. That places the fronts. A grid point takes the composition of the fluid just downstream of it, and an interval the mass-weighted composition of what it holds.
- The hydrostatic increment of an interval uses the density of its composition. At a point with a mixture the wall stress is the volume-weighted mean of each fluid's wall stress at the same velocity, with its own density and rheology.
- A conduit keeps at most 64 batches. Beyond that, the two neighbours whose merge mixes the least mass are merged.

**Nodes.** What flows into a node over the step mixes by mass and leaves with that composition: eq. (92) of [2], over the exchanges that actually flow into the node.
- The pump node injects the composition set for it (`HydraulicModel.SetPumpedFluid`). A pressure node lets in fluid of its own composition.
- Links carry the composition of their upstream node.
- The storage of a node is a dead volume. It takes up the mass the node gains, with the composition flowing through, and gives back the mass it loses, with its own composition.
- A front crossing a node is mixed over one step of flow, a few centimetres of well.

**Moving string.** The events of section 3.10 carry the fluids over. A new stand keeps the old fluids at their material MDs and holds the pumped fluid in its new part. A wellbore rebuild keeps them at their wellbore-grid positions. Each event books its change of each fluid.

**Approximations.**
- Lumped elements carry no batches. A front passes them at once, and they hold the mean density of their two nodes.
- A point's density steps when a front crosses it, and so do the node and link densities at a branch end. A column at rest keeps sloshing slightly (about 0.01 kg/s in the U-tube test of section 5).
- The batches hold the mass transported in. The pressure field of a conduit drifts from it by the inventory residual of section 3.10. An event keeps that ratio, so that it books the change of the field only.
- The rebuild of the moving wellbore uses the density of fluid 0 for the points that were inside the lumped open hole.

In mode `TwoWay` the mechanics takes the string and annulus densities from the same profiles (section 4), so it sees the new fluids.

### 3.12 Transient temperature

With `Configuration.HydraulicTransientTemperature` the temperature stops being the geothermal field of section 3.5: it is carried with the fluid, which exchanges heat with the pipe, the other fluid and the rock (`Network/ConduitBranch.Thermal.cs`, `Network/ThermalTransport.cs`, `SubModels/Thermal/`; derivation note D5 in `Plans/`). Off, none of this runs, and the results are the same, bit for bit. The start is the geothermal field.

**Energy equation.** In a conduit, with $\beta=-(\partial\rho/\partial T)_p/\rho$:

$$
\rho c_p\frac{DT}{Dt}=\beta T\frac{Dp}{Dt}+F_w u+q
$$

- $F_w u\ge 0$ is the work of the wall friction of section 3.6, dissipated in the fluid.
- $q$ is the heat from the walls per unit volume.
- The pressure work uses $Dp/Dt$ of the previous step. The waves therefore keep the isothermal sound speed of section 3.5 and become isentropic within a few steps.

Across a lumped element, the steady-flow energy equation gives the fluid, per unit mass,

$$
c_p\,\Delta T=(1-\beta T)\frac{\Delta p_f}{\rho}+\beta T\,g\,\Delta z-w_{shaft}
$$

$\Delta p_f$ is the frictional pressure loss, $\Delta z$ the descent in the direction of the flow, and $w_{shaft}$ the work a mud motor gives its shaft, $\eta V\Delta p_m\omega_{rel}/\dot m$. Across the bit nozzles the mud heats by about $(1-\beta T)\Delta p/(\rho c_p)$, half a kelvin per 20 bar. The heat goes to the downstream node.

**Transport.** Each grid point holds its dual cell, the half intervals on its two sides.
- Finite volumes, explicit. The mass rate through each face carries the temperature of the face, reconstructed from the upwind side with Koren's limiter: third order where the temperature is smooth, no new extremum at a front.
- The update is written with the mass balance of the cell, $m_i\Delta T_i=\Delta t\sum_f\dot m_f(T_f-T_i)+\Delta t\,Q_i/c_p$, so a uniform temperature stays uniform and the heat is conserved.
- The hydraulic step takes $DT/Dt=\Delta T_i/\Delta t+u_i\,\partial T/\partial s$ (centred, at mid-step) in the thermal term of section 3.2. It keeps the mass balance consistent with the temperature carried.
- A semi-Lagrangian step does not work here: at Courant numbers $|u|/c\approx10^{-3}$, monotone cubic interpolation does not move a front, and unlimited interpolation is not conservative.
- The half cell at an end where fluid enters holds the temperature a little downstream of the end; the node holds that of the end.

**Nodes.** What flows into a node mixes by heat capacity. The pump injects at the inlet temperature, `Configuration.FluidTemperature` (`HydraulicModel.SetInletTemperature` during a run). A node's storage is a dead volume with its own temperature, as in section 3.11.

**Walls.**
- String to annulus, at each annulus point, through the film of the bore, the steel and the film of the outer surface; the pipe stores no heat:

$$
q'=\frac{T_s-T_a}{R'},\qquad R'=\frac{1}{h_b\pi D_i}+\frac{\ln(D_o/D_i)}{2\pi k_w}+\frac{1}{h_p\pi D_o}
$$

  The string temperature is interpolated at the annulus point's MD, and the heat is given back to the two string points around it with the same weights.
- Rock around each annulus and open-hole point (`FormationColumn`): radial conduction, implicit, cells spaced geometrically from the hole wall to 10 m (at least four hole radii), held at the undisturbed temperature there. The wall exchanges with the fluid through the film coefficient of the hole.
- No casing or cement layers. Lumped string items and the lumped open hole exchange no heat.

**Film coefficients** (`IConvectiveHeatTransferModel`, default `GnielinskiConvection`). Re and Pr with the apparent viscosity at $8|u|/D_h$ in a pipe and $12|u|/D_h$ in an annulus. Laminar below Re = 2300 (Nu = 4.364 in a pipe, the Kays–Leung table for each wall of an annulus), Gnielinski above $10^4$ with the Petukhov–Roizen factors of the two annulus walls, linear in between. Refreshed every second.

**Properties.**
- $c_p$ and $k$ linear in $T$ from the fluid description, or 2000 J/(kg·K) and 0.8 W/(m·K). Mixtures weight $c_p$ by mass and $k$ by volume.
- Rock: `HydraulicFormationConductivity` (2.0 W/(m·K)), `HydraulicFormationHeatCapacity` (2.2·10⁶ J/(m³·K)). Steel: `HydraulicPipeWallConductivity` (45 W/(m·K)).
- Density, rheology and sound speed follow the carried temperature.

**Moving string.** The events of section 3.10 carry the temperatures and the rock columns over; a new stand holds mud at the inlet temperature.

**Outputs** (`HydraulicModel`). `BottomholeTemperature` (the node outside the bit), `FlowOutTemperature`, `StringTemperatureAt`, `AnnulusTemperatureAt` and the heat balance `HeatBalance`: the heat of the fluid and of the rock, and what the pumps, the returns, the outer radius of the rock, friction and pressure work gave since the start.

## 4. Coupling between the models

`Config.HydraulicCouplingMode` selects how the two models run together. The paths in this section are relative to `Simulator/`.

| Mode | Hydraulic model | Exchange |
|---|---|---|
| `Off` (default) | none | – |
| `Uncoupled` | static layout at the initial position of the string, driven by the pump-rate and back-pressure set points | none |
| `OneWay` | follows the position and motion of the string; optional eccentricity and rotation factors | mechanics → hydraulics |
| `TwoWay` | as `OneWay`; it also loads the string | mechanics ↔ hydraulics |

In modes `Off`, `Uncoupled` and `OneWay` the mechanics takes its pressures and fluid forces from its own static flow model (section 2). Its results are therefore the same in these modes, bit for bit, which the tests check. In mode `TwoWay` the static model holds a reference state, and the transient hydraulics adds the departures from it (below).

**Order of the calls in one outer step** (`Solver.OuterStep`, step $\Delta t_o$):
1. The set points go to the mechanics and the top-drive controller.
2. If the string moves, the mechanics updates its trajectory-dependent data. When a new element enters the string, the mechanics adds it; in modes `OneWay` and `TwoWay` the hydraulics adds the same length to the top of its string interior.
3. The pump rate and back pressure go to the hydraulic boundary conditions.
4. In mode `Uncoupled`, the hydraulics advances by $\Delta t_o$.
5. In mode `TwoWay`, the loads of the hydraulic state at $t$ on the string at $t$ go to the mechanics; they stay fixed over the step.
6. The mechanics advances by $\Delta t_o$ in its inner steps.
7. In modes `OneWay` and `TwoWay`, the state of the mechanics at $t+\Delta t_o$ is captured. In mode `TwoWay` with a motor, the motor law of the mechanics over the step goes to the motor element. The hydraulics then advances from the previous capture to this one.

The coupling is explicit, mechanics first. The hydraulics cannot go first: its kinematics interpolates between two captured states of the string and cannot correct a predicted one.

**What is captured** (`Hydraulics/Coupling/MechanicalToHydraulic.cs`). Per lateral node $k$:
- the reference MD $\xi_k$ and the current MD $x_k$;
- the axial velocity $v_k$ and acceleration $a_k$, positive downwards;
- the angular velocity $\Omega_k$ of the surface the annular fluid wets: the sleeve's where the node carries one, otherwise the pipe's, interpolated from the axial-torsional nodes;
- the lateral displacements $X_k$ and $Y_k$ from the hole axis.

The capture also holds Poisson's ratio of the string, the hole depth and whether the bit is on bottom.

**Between two captures** (`Hydraulics/Coupling/StringKinematics.cs`). The hydraulic sub-steps need the string at intermediate times:
- **Axial position:** cubic Hermite in time, through the positions and velocities of the two captures. With $\sigma=(t-t_n)/\Delta t_o$:

$$
x(\sigma)=\left(2\sigma^3-3\sigma^2+1\right)x_n+\left(\sigma^3-2\sigma^2+\sigma\right)\Delta t_o\,v_n+\left(-2\sigma^3+3\sigma^2\right)x_{n+1}+\left(\sigma^3-\sigma^2\right)\Delta t_o\,v_{n+1}
$$

  The velocity and the acceleration are its time derivatives.
- **Rotation and lateral offsets:** linear in time.
- **Along an element:** every quantity is linear between its two nodes. The axial strain is $\varepsilon_e=(x_{e+1}-x_e)/(\xi_{e+1}-\xi_e)-1$.

The Hermite form matches the captured positions and velocities at both ends of the step. The string's acceleration within a step is therefore linear in time, and it can jump from one step to the next.

**Loads on the string in mode `TwoWay`** (`Hydraulics/Coupling/HydraulicToMechanical.cs`, derivation note D3). The effective tension $T_e=T_w+p_aA_o-p_iA_i$ is the model's tension. Its reference state is the mud at rest, pumps off, with both columns at the wellhead pressure; in this mode the static tension has no Poisson term, the pressure-induced lateral stiffness $k^p$ is zero, and the configured pump pressure does not enter the static profiles (the SPP is an output). Per lateral element $k$, between its nodes at their current MDs, the change of distributed load, positive downwards, is

$$
\Delta q_k L_k=-A_o\left(p_a(x_{k+1})-p_a(x_k)\right)+A_i\bar\rho_i g\,\Delta z_k-w^{R}_{f,k}\cos\bar\theta_k L_k+\tau_p\,\pi d_o L_k-\frac{d}{dt}\int_k\rho A_i w\,dx,
$$

- $p_a$ is the annulus pressure along the string, with the air pressure above the outlet and the hydrostatic column of the mud below the bottomhole node;
- $w^R_{f,k}$ is the fluid part of the reference buoyant weight;
- $\tau_p$ is the stress of the annular mud on the string surface: the inner-wall stress of the annulus friction law at the wall's own velocity, with the stage 7 correction, plus the drag of the tool joints, $K_d\rho u|u|/2$ per unit flow area spread over the body perimeter. The friction and joint losses inside the string need no term: the string and its mud form one system for $T_e$;
- $w$ is the mud velocity relative to the pipe.

Half of each element's load goes to each of its nodes, then to the axial nodes by the consistent nodal load. Point loads: the momentum inflow $\rho A_iw^2$ at the top of the hydraulic string, the jet reaction $-\dot m^2/(\rho A_{TFA})$ at the bit, the pump-off force $-\Delta p_{bit}A_{po}$ while on bottom (`Configuration.BitPumpOffArea`, 0 by default), and the change of the annulus load above the top node when it lies below the outlet. The strain law $EA\varepsilon=T_e-(1-2\nu)(p_aA_o-p_iA_i)$ enters through a Poisson force per axial element, $\Pi_e=k_e\sum_{k\in e}L_k/(E_kA_k)\,(1-2\nu)(\Delta p_aA_o-\Delta p_iA_i)$, the departures from the reference pressures. Above the top of the hydraulic string interior the pressure keeps the departure it has at that top. The mud inside the string adds to the axial lumped mass. The lateral fluid mass is unchanged.

At the start, the string takes its axial equilibrium under the loads of the initial steady circulation (`Configuration.HydraulicInitialEquilibrium`), unless the bit would reach the hole bottom; the hydraulics is then rebuilt around the moved string.

**Mud motor in mode `TwoWay`** (`Hydraulics/Coupling/HydraulicMotorCoupling.cs`, derivation note D4). The stator is the motor housing and turns with the last axial–torsional node, $\omega_{stator}=\omega_{N_a-1}$, as in the other modes. Over an outer step:
- **Mechanics.** It takes the flow through the motor from the hydraulic state at $t$, $Q=\dot m/\rho$ at the density of the motor element, extrapolated linearly from the two last states. At every inner step the torque is $T=\eta V Q_L^{-1}(Q-V\omega_{rel})$, and the rotor is implicit in it, $\omega^+=\omega+\delta t\,F/(I+\delta t\,k)$ with $k=\eta V^2/Q_L'$ and $I=I_{rotor}+M_{rotor}\delta^2N_{rotor}^2$.
- **Hydraulics.** Its motor element then takes the law of the mechanics over the step, linear about its means: $\Delta p_m=\bar{\Delta p}+Z(Q-\bar Q)$, with $\bar{\Delta p}=\bar T/(\eta V)$, $\bar Q$ the mean flow the mechanics took, and $Z=1/\left(Q_L'(\bar{\Delta p})+\eta V^2\Delta t_o/(2I)\right)$ its impedance over the step (the leakage in parallel with the rotor accelerating). Solving the law from the rotor speed in the hydraulics would magnify the flow lag by $1/Q_L'$; imposing $\bar{\Delta p}$ alone is unstable, since it lags the inertia of the rotor.
- **Start.** With `HydraulicInitialEquilibrium` the rotor starts at the no-load speed of the flow at the bit, and the hydraulics is rebuilt with it.

## 5. Validation

The unit tests in `SimulatorTest/` check the models against analytical solutions, reference cases and conservation laws.

**Mechanical model**

| Test class | What it checks |
|---|---|
| `DiscretizationTests` | Axial nodes coincide with lateral nodes; a linear field is reproduced at the lateral nodes; consistent loads preserve force and moment; short axial elements are merged up to the minimum length, keeping mass, inertia and stiffness; an added element keeps the node positions and is the next one above the string |
| `BitRockTests` | The weight on bit decelerates the bit, linearly; the Detournay cutting weight and torque follow $\epsilon$; the contact weight is a reaction below $Rl\sigma$; the depth of cut reaches $2\pi V/(N\omega)$; the 1 mm on-bottom tolerance; a string lowered on bottom drills, with WOB above $Rl\sigma$ |
| `ShortComponentMergingTests` | No lateral element is shorter than the minimum; the merged bit and stabiliser keep mass, inertia, series stiffnesses and volumes, and take the bit diameter for the contact; the suggested time step falls below the inner step with the 0.35 m bit and above it once merged; the merged string stays healthy for 3 s |
| `StaticForceBalanceTests` | The static tension at every node against an independent balance of the true forces on the raw parts (steel weight, pressure on the bit end and on every shoulder), in vertical and deviated wells, with and without tool joints and BHA steps, also after a new element; the pressures follow the nodes after a new element |
| `SimulatorFlowTests` | The static profiles with given PVT parameters, and with brine and base-oil mixing, are unchanged |
| `SimulatorTrajectoryTests` | Survey and trajectory inputs with the same stations agree; stations are sorted and a tie-in point is prepended; TVD and inclination at the nodes and at any MD |
| `SimulatorWellboreTests` | The hole diameter at any MD, and at the nodes in agreement with the clearance |

**Hydraulic model**

| Test class | What it checks |
|---|---|
| `GroundworkTests` | The PVT polynomial, its guard and its inversion; the hydrostatic march: $\rho g\,\mathrm{TVD}$ in a deviated well, the exponential solution at constant compressibility, fourth order in the step; the ECD uses gauge pressure; flow-rate set points at suction conditions |
| `SingleConduitTests` | A fluid at rest stays at rest; a pressure step arrives after $L/c$ and reflects with the right sign at closed and pressure ends; the Joukowsky surge of an instant valve closure; laminar (Hagen–Poiseuille) and turbulent (Darcy–Weisbach with Colebrook–White) steady states, with an error that decreases with the grid spacing; the mass balance of a pipe being filled; no damping at Courant number 1 and first-order damping in $\Delta s$ otherwise; the CFL limit and the sub-steps; steady flow along a temperature gradient; reflection and transmission at an area change |
| `NewtonianWallFrictionTests` | $8\mu u/D$; Reed–Pilehvari in turbulent pipe flow and its transition blend; the laminar annulus of Lamb; Reed–Pilehvari on $D_{eff}$ in the annulus; Couette–Poiseuille with a moving inner wall |
| `NonNewtonianFrictionTests` | Buckingham–Reiner for Bingham pipe flow; Herschel–Bulkley and Quemada reference cases in pipes and annuli; a yield stress holds a static column up to $4\tau_yL/D$; no jump of the wall stress across regimes; the Newtonian limit; fits per pressure and temperature with each of the five laws, and their interpolation; the same losses with the Herschel–Bulkley, Robertson–Stiff and Quemada fits of one mud; with a moving string: the clinging of the exact laminar Newtonian solution, the stress of each wall in turbulent flow, and no jump across regimes |
| `UTubeTests` | Steady circulation against the march and the ECD; pump start and stop, with the pit balance; trapped pressure; reverse flow; convergence of the node clusters |
| `DrillStringInteriorTests` | The geometry; SPP against the march; the travel time; the Joukowsky bound on a pump stop; the lumped laws; the inverse of the orifice law; continuity of the tool losses |
| `ColumnSeparationTests` | A closed pipe draining through a valve separates and conserves mass; mud free-falls in the string after the pumps stop and refills when they restart |
| `AnnularCorrectionTests` | The eccentricity and rotation factors and the Taylor number equal the thesis values; the Taylor number uses the viscosity behind $Re'$; the eccentricity factor is within 2 % ($\kappa\le0.7$) and 6 % ($\kappa=0.9$) of the exact laminar Newtonian solution for $e\le0.95$; inputs outside the fitted ranges are reported |
| `StickingTests` | A yield stress holds a static column up to 4τ_y·L/D and lets it flow above; an uneven pressure profile within the yield gradient stays; a pump stop ends at rest; the well starts to flow above its yield pressure and keeps that pressure after a stop; dead band of a lumped passage; drag of a stuck mud on the string; heat of the yield stress |
| `GelTests` | The gel holds more the longer the mud rests, and yields above it; flow breaks it and leaves the pressure of the mud without gel; the well needs a higher pressure after a stop; rotation of the string breaks the gel of the annulus and not that inside the string; the gel survives bit crossings and a new string element; drag on the string; the fit to a gel table; the setting, and the errors for a mud that cannot gel |
| `MovingStringTests` | A string at rest keeps its state and circulates like the static layout; running in displaces the closed volume of the string, with or without a float valve; a tripping cycle returns the pit; drilling appends grid points; a new stand lengthens the top; the check valve stops reverse flow; running in raises the bottom-hole pressure with a yield-stress mud and with a thin mud in circulation; the Robertson–Stiff and Quemada fits of a mud give the circulating pressure and surge of its Herschel–Bulkley fit; mode `OneWay` follows a new element added by the mechanics and leaves the mechanics unchanged |
| `SolverIntegrationTests` | Mode `Uncoupled` leaves the mechanics unchanged; SPP and BHP equal those of the stand-alone U-tube; the set points drive the pump through its ramp; a Herschel–Bulkley mud needs a higher pump pressure than the Newtonian fluid; unknown coupling modes are rejected |
| `MudMotorTests` | The leakage law is odd and increasing, and its inverse exact; the calibration reproduces the speed–torque curve at the nominal flow; the motor element at no load, rated load, stall, back-driving, reverse flow and zero flow; the hydraulic power is the mechanical power plus the leakage loss; the torque falls with the rotor speed at the slope the rotor uses; mode `TwoWay` with no flow and off bottom, where the bit turns at $Q/V$; more WOB raises the motor drop and the SPP; a pump start converges with the coupling step, at first order (explicit, slow) |
| `NetworkComponentTests` | The float valve opens at its cracking pressure, and the bit drop carries it; the surface lines add $CQ^2$ between the stand-pipe and the string; the MPD choke follows its orifice law, also after a change of area, and the BHP carries its back pressure; the bearing leak and the nozzles share the flow by their areas; the mass balance of a network with all components; mode `TwoWay` with the components around the moving string |
| `CompositionTransportTests` | The mixture adds the specific volumes, gives eq. (18) and Wood's sound speed, and passes the PVT contract; a fluid that is never pumped changes nothing, bit for bit; a pill circulated around a 600 m well returns after the volume of the conduits (437.0 s, against 437.8 s), with every fluid balanced and a mixed zone of at most 1.2 m; a heavy pill placed in the string U-tubes, the top of the string draining, and ends at hydrostatic balance; a pill near the bit through bit crossings, and a stand added while the pill is pumped; the simulator pumps a second fluid of its configuration at the same volumetric rate |
| `LumpedHydraulicElementContract` | The linear resistance, the orifice, the tool losses, conduit friction, the series and parallel elements and the motor, stopped and turning: non-negative inertance and storage, continuity across zero pressure difference, derivatives against finite differences, and passivity and symmetry where they apply. The check valve has none: finite differences do not resolve it near zero flow |
| `TwoWayCouplingTests` | Mode `TwoWay` at rest stays close to mode `Off`; the loads vanish for the reference state; the effective tension under circulation matches an independent force balance on the raw parts (pressure on every shoulder, exact laminar shear, joint drag, interior weight, jet); the bit moves as the strain law with the Poisson term says; a pump start runs healthy and lowers the hookload; a back pressure pushes the string out of the well by $A_op_{wh}$; the pump pressure stays out of the static profiles; the hookload converges with the coupling step (explicit, slow) |

**Not yet tested.**
- **Mechanical dynamics.** The equations of motion have no tests of their own, beyond the discretisation: no natural frequencies, wave speeds, or torque and drag against a reference.
- **Moving string, convergence.** Not covered yet:
  - the convergence, with refinement, of the disturbances at a bit crossing and at a new element;
  - a sudden stop in a closed well, with its period $4L/c$;
  - surge pressures against Burkhardt's method;
  - the convergence with the coupling step.

## 6. References

1. SPE paper 230785-MS, on the Simulator4nDOF transient torque-and-drag model. https://doi.org/10.2118/230785-MS
2. E. Cayeux, "Multi-component, multi-phase, transient hydraulic model based on the method of characteristics", OMAE2026-176602, Proceedings of the ASME 2026 45th International Conference on Ocean, Offshore and Arctic Engineering, Tokyo, 2026.
3. E. Cayeux, *Mathematical Modelling of the Drilling Process for Real-time Applications in Drilling Simulation, Interpretation and Assistance*, Dr. Philos. thesis, University of Stavanger, 2019 (UiS thesis no. 506).

Methods and correlations named in the text:
- **Transients and column separation:** E. B. Wylie and V. L. Streeter, *Fluid Transients in Systems*, Prentice Hall, 1993.
- **Non-Newtonian Reynolds number:** A. B. Metzner and J. C. Reed, "Flow of non-Newtonian fluids: correlation of the laminar, transition, and turbulent-flow regions", *AIChE Journal* 1(4), 1955.
- **Transitional and turbulent friction, Newtonian and non-Newtonian:**
  - D. W. Dodge and A. B. Metzner, "Turbulent flow of non-Newtonian systems", *AIChE Journal* 5(2), 1959;
  - T. D. Reed and A. A. Pilehvari, "A new model for laminar, transitional, and turbulent flow of drilling muds", SPE 25456, 1993: the effective diameter, the transitional factor and the blend.
  - K. S. Bjørkevoll et al., SPE/IADC 79843, 2003: the build-up of the gel and its fast and slow break-down.
  - A. Gandelman et al., SPE/IADC 105881, 2007: the influence of the temperature on the gel strength.
- **Regime limits of the faster method:** D. Guillot, "Rheology of well cement slurries", in E. B. Nelson (ed.), *Well Cementing*, Elsevier, 1990.
- **Eccentric annuli:**
  - M. Haciislamoglu and J. Langlinais, "Non-Newtonian flow in eccentric annuli", *Journal of Energy Resources Technology* 112(3), 1990;
  - M. Haciislamoglu and U. Cartalos, "Practical pressure loss predictions in realistic annular geometries", SPE 28304, 1994.
- **Bit–rock interaction:** E. Detournay and P. Defourny, "A phenomenological model for the drilling action of drag bits", *International Journal of Rock Mechanics and Mining Sciences* 29(1), 1992.
- **Rotating annular fluid:** R. J. Fritz, "The effects of an annular fluid on the vibrations of a long rotor", *Journal of Basic Engineering* 92(4), 1970.

