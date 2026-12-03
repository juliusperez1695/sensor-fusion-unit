Here is the complete end-to-end procedure for implementing a 15-state Error-State Multiplicative Extended Kalman Filter (ES-MEKF) fusing a 6-DOF IMU, DVL, and USBL in a standard North-East-Down (NED) navigation frame.
------------------------------
## 1. Required Parameters & State Definitions## A. Fixed Calibration & Physical Parameters
Before running the filter, you need:

   1. Gravity vector (NED): $\mathbf{g}^n = [0, 0, +9.80665]^T \text{ m/s}^2$
   2. Lever arms (Body frame offsets from IMU center):
   * $\mathbf{l}_{\text{DVL}}^b \in \mathbb{R}^3$: vector from IMU to DVL acoustic center
      * $\mathbf{l}_{\text{USBL}}^b \in \mathbb{R}^3$: vector from IMU to USBL transponder
   3. Sensor-to-Body Rotations: $\mathbf{R}_{\text{DVL}}^b$ (aligns DVL axes to vehicle Forward-Right-Down body frame)
   4. Noise Densities & Random Walks (from datasheets/Allan variance):
   * Accelerometer white noise $\sigma_{an}$, bias random walk $\sigma_{aw}$
      * Gyroscope white noise $\sigma_{gn}$, bias random walk $\sigma_{gw}$
      * DVL velocity covariance $\mathbf{R}_{\text{DVL}} \in \mathbb{R}^{3\times 3}$
      * USBL position covariance $\mathbf{R}_{\text{USBL}} \in \mathbb{R}^{3\times 3}$
   
## B. Nominal State vs. Error State
The filter splits state tracking into a 16D Nominal State (large-signal, non-linear kinematics) and a 15D Error State (small-signal linear perturbations tracked in the 15× 15 covariance matrix $\mathbf{P}$):

* Nominal State ($\mathbf{x}$):
$$
\mathbf{x} = \begin{bmatrix} \mathbf{p}^n \\ \mathbf{v}^n \\ \mathbf{q}_{b}^{n} \\ \mathbf{b}_a \\ \mathbf{b}_g \end{bmatrix} \in \mathbb{R}^{16}$$ 
where $\mathbf{p}^n$ is NED position, $\mathbf{v}^n$ is NED velocity, $\mathbf{q}_b^n = [q_w, q_x, q_y, q_z]^T$ rotates body vectors to NED ($\mathbf{R} = \mathbf{R}(\mathbf{q}_b^n)$), and $\mathbf{b}_a, \mathbf{b}_g$ are IMU biases.
* Error State ($\delta\mathbf{x}$):
$$
\delta\mathbf{x} = \begin{bmatrix} \delta\mathbf{p} \\ \delta\mathbf{v} \\ \delta\boldsymbol{\theta} \\ \delta\mathbf{b}_a \\ \delta\mathbf{b}_g \end{bmatrix} \in \mathbb{R}^{15}$$ 
True states relate to nominal states via $\mathbf{p}_{\text{true}} = \mathbf{p} + \delta\mathbf{p}$, $\mathbf{v}_{\text{true}} = \mathbf{v} + \delta\mathbf{v}$, and $\mathbf{q}_{\text{true}} = \mathbf{q} \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\boldsymbol{\theta} \end{bmatrix}$.

------------------------------
## 2. Initialization Procedure

   1. Position ($\mathbf{p}_0^n$): Set to the first valid USBL fix (accounting for lever arm if needed).
   2. Velocity ($\mathbf{v}_0^n$): Set to $\mathbf{0}$ (if stationary at surface/deck) or first rotated DVL reading.
   3. Attitude ($\mathbf{q}_0$): Hold stationary briefly and average accelerometer readings $\bar{\mathbf{a}}$ to compute initial roll and pitch:
   $$\phi_0 = \text{atan2}(-a_y, -a_z), \quad \theta_0 = \text{atan2}\left(a_x, \sqrt{a_y^2 + a_z^2}\right)$$ 
   Set initial yaw ψ₀ from known launch heading (or 0 with high initial yaw variance), then convert (φ₀, θ₀, ψ₀) to $\mathbf{q}_0$.
   4. Biases ($\mathbf{b}_{a,0}, \mathbf{b}_{g,0}$): Initialize $\mathbf{b}_{g,0}$ from stationary gyro average; set $\mathbf{b}_{a,0} = \mathbf{0}$.
   5. Covariance ($\mathbf{P}_0$): Diagonal matrix reflecting initial uncertainty (e.g., large variance on yaw $\sigma_{\psi,0}^2 \approx (30^\circ)^2$ since there is no magnetometer).

------------------------------
## 3. Step A: High-Rate IMU Prediction (100–400 Hz)
Run every time a new IMU packet $(\mathbf{a}_m, \boldsymbol{\omega}_m)$ arrives with time step Δ t:
## 1. Bias-Correct Measurements
$$\hat{\mathbf{a}} = \mathbf{a}_m - \mathbf{b}_a, \qquad \hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_m - \mathbf{b}_g$$ 
## 2. Propagate Nominal State
Let $\mathbf{R} = \mathbf{R}(\mathbf{q}_k)$:
$$\mathbf{p}_{k+1} = \mathbf{p}_k + \mathbf{v}_k \Delta t + \frac{1}{2}(\mathbf{R}\hat{\mathbf{a}} + \mathbf{g}^n)\Delta t^2$$ 
$$\mathbf{v}_{k+1} = \mathbf{v}_k + (\mathbf{R}\hat{\mathbf{a}} + \mathbf{g}^n)\Delta t$$ 
$$\mathbf{q}_{k+1} = \mathbf{q}_k \otimes \mathbf{q}\{\hat{\boldsymbol{\omega}}\Delta t\}, \quad \text{where } \mathbf{q}\{\boldsymbol{\phi}\} = \begin{bmatrix} \cos(\Vert{}\boldsymbol{\phi}\Vert{}/2) \\ \frac{\boldsymbol{\phi}}{\Vert{}\boldsymbol{\phi}\Vert{}}\sin(\Vert{}\boldsymbol{\phi}\Vert{}/2) \end{bmatrix}$$ 
$$\mathbf{b}_{a,k+1} = \mathbf{b}_{a,k}, \qquad \mathbf{b}_{g,k+1} = \mathbf{b}_{g,k}$$ 
(Normalize $\mathbf{q}_{k+1} \leftarrow \mathbf{q}_{k+1}/\Vert{}\mathbf{q}_{k+1}\Vert{}$ after multiplication.)
## 3. Propagate Error Covariance ($\mathbf{P}$)
Build the continuous-time error-state transition Jacobian $\mathbf{F}_c$ (using skew-symmetric matrix $[\mathbf{u}]_\times$):
$$\mathbf{F}_c = \begin{bmatrix} \mathbf{0}_3 & \mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & -\mathbf{R}[\hat{\mathbf{a}}]_\times & -\mathbf{R} & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & -[\hat{\boldsymbol{\omega}}]_\times & \mathbf{0}_3 & -\mathbf{I}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \end{bmatrix}$$ 
Discretize $\mathbf{\Phi} \approx \mathbf{I}_{15} + \mathbf{F}_c \Delta t$ and compute discrete process noise $\mathbf{Q}_d$ from $\mathbf{G}_c \mathbf{Q}_c \mathbf{G}_c^T \Delta t$ where:
$$\mathbf{G}_c = \begin{bmatrix} \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ -\mathbf{R} & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & -\mathbf{I}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{I}_3 & \mathbf{0}_3 \\ \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{I}_3 \end{bmatrix}, \quad \mathbf{Q}_c = \text{diag}(\sigma_{an}^2\mathbf{I}_3,\; \sigma_{gn}^2\mathbf{I}_3,\; \sigma_{aw}^2\mathbf{I}_3,\; \sigma_{gw}^2\mathbf{I}_3)$$ 
Update covariance:
$$\mathbf{P}_{k+1\vert{}k} = \mathbf{\Phi} \mathbf{P}_{k\vert{}k} \mathbf{\Phi}^T + \mathbf{Q}_d$$ 
------------------------------
## 4. Step B: Asynchronous Measurement Updates
Whenever a DVL (typically 1–10 Hz) or USBL (typically 0.1–1 Hz) measurement arrives, run the corresponding update block. (Note: During underwater motion, gravity observability from the accelerometer alone is corrupted by vehicle linear acceleration; DVL velocity updates provide the horizontal acceleration reference that keeps roll and pitch bounded.)
## Case 1: DVL Velocity Update ($\mathbf{z}_{\text{DVL}} \in \mathbb{R}^3$)

   1. Transform DVL measurement to body frame:
   $$\mathbf{v}_m^b = \mathbf{R}_{\text{DVL}}^b \mathbf{z}_{\text{DVL}}$$ 
   2. Predict body-frame velocity at DVL location (accounting for lever-arm tangential velocity $\hat{\boldsymbol{\omega}} \times \mathbf{l}_{\text{DVL}}^b$):
   $$\hat{\mathbf{v}}_m^b = \mathbf{R}^T \mathbf{v}^n + [\hat{\boldsymbol{\omega}}]_\times \mathbf{l}_{\text{DVL}}^b$$ 
   3. Innovation:
   $$\mathbf{y}_{\text{DVL}} = \mathbf{v}_m^b - \hat{\mathbf{v}}_m^b$$ 
   4. Measurement Jacobian ($\mathbf{H}_{\text{DVL}} \in \mathbb{R}^{3\times 15}$):
   Taking partial derivatives of $\hat{\mathbf{v}}_m^b$ with respect to $[\delta\mathbf{p}, \delta\mathbf{v}, \delta\boldsymbol{\theta}, \delta\mathbf{b}_a, \delta\mathbf{b}_g]$:
   $$\mathbf{H}_{\text{DVL}} = \begin{bmatrix} \mathbf{0}_3 & \mathbf{R}^T & [\mathbf{R}^T \mathbf{v}^n]_\times & \mathbf{0}_3 & [\mathbf{l}_{\text{DVL}}^b]_\times \end{bmatrix}$$ 
   5. Run EKF Update & Error Injection (see Step C below using $\mathbf{R}_{\text{meas}} = \mathbf{R}_{\text{DVL}}^b \mathbf{R}_{\text{DVL}} (\mathbf{R}_{\text{DVL}}^b)^T$).

## Case 2: USBL Position Update ($\mathbf{z}_{\text{USBL}} \in \mathbb{R}^3$)
(Ensure USBL acoustic travel-time latency is compensated or fused via timestamp buffer if latency > 0.5 s.)

   1. Predict USBL transponder position in NED:
   $$\hat{\mathbf{p}}_{\text{USBL}}^n = \mathbf{p}^n + \mathbf{R} \mathbf{l}_{\text{USBL}}^b$$ 
   2. Innovation:
   $$\mathbf{y}_{\text{USBL}} = \mathbf{z}_{\text{USBL}} - \hat{\mathbf{p}}_{\text{USBL}}^n$$ 
   3. Measurement Jacobian ($\mathbf{H}_{\text{USBL}} \in \mathbb{R}^{3\times 15}$):
   $$\mathbf{H}_{\text{USBL}} = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 & -\mathbf{R}[\mathbf{l}_{\text{USBL}}^b]_\times & \mathbf{0}_3 & \mathbf{0}_3 \end{bmatrix}$$ 
   4. Run EKF Update & Error Injection (see Step C below using $\mathbf{R}_{\text{meas}} = \mathbf{R}_{\text{USBL}}$).

------------------------------
## 5. Step C: Kalman Gain, Injection & Error-State Reset
For whichever sensor update just triggered (with innovation $\mathbf{y}$, Jacobian $\mathbf{H}$, and noise $\mathbf{R}_{\text{meas}}$):

   1. Outlier Rejection (Mahalanobis Gate):
   $$\mathbf{S} = \mathbf{H} \mathbf{P} \mathbf{H}^T + \mathbf{R}_{\text{meas}}, \qquad d^2 = \mathbf{y}^T \mathbf{S}^{-1} \mathbf{y}$$ 
   If $d^2 > \chi^2_{3,\,0.99}$ (≈ 11.34), reject the reading (vital for USBL acoustic multipath spikes and DVL bottom-lock loss).
   2. Kalman Gain & Error-State Estimate:
   $$\mathbf{K} = \mathbf{P} \mathbf{H}^T \mathbf{S}^{-1}, \qquad \delta\hat{\mathbf{x}} = \mathbf{K} \mathbf{y}$$ 
   3. Update Covariance (Joseph Form for numerical stability):
   $$\mathbf{P} \leftarrow (\mathbf{I}_{15} - \mathbf{K}\mathbf{H}) \mathbf{P} (\mathbf{I}_{15} - \mathbf{K}\mathbf{H})^T + \mathbf{K} \mathbf{R}_{\text{meas}} \mathbf{K}^T$$ 
   4. Inject Error State into Nominal State:
   $$\mathbf{p}^n \leftarrow \mathbf{p}^n + \delta\hat{\mathbf{p}}$$ 
   $$\mathbf{v}^n \leftarrow \mathbf{v}^n + \delta\hat{\mathbf{v}}$$ 
   $$\mathbf{q}_b^n \leftarrow \text{normalize}\!\left(\mathbf{q}_b^n \otimes \begin{bmatrix} 1 \\ \frac{1}{2}\delta\hat{\boldsymbol{\theta}} \end{bmatrix}\right)$$ 
   $$\mathbf{b}_a \leftarrow \mathbf{b}_a + \delta\hat{\mathbf{b}}_a, \qquad \mathbf{b}_g \leftarrow \mathbf{b}_g + \delta\hat{\mathbf{b}}_g$$ 
   5. Reset Error State:
   Set $\delta\hat{\mathbf{x}} = \mathbf{0}_{15\times 1}$. (Optionally apply covariance reset Jacobian $\mathbf{P} \leftarrow \mathbf{G}\mathbf{P}\mathbf{G}^T$ with $\mathbf{G} = \text{diag}(\mathbf{I}_6, \mathbf{I}_3 - [\frac{1}{2}\delta\hat{\boldsymbol{\theta}}]_\times, \mathbf{I}_6)$, though for small updates $\mathbf{G} \approx \mathbf{I}_{15}$).

------------------------------
## Key Practical Edge Cases to Handle

* DVL Bottom-Lock Loss: Check the DVL's validity/bottom-track flag on every packet. If bottom-lock is lost in deep water, do not feed zero velocity into the filter; either skip the update or switch to water-track mode (which requires adding a 3D ocean current state to the filter).
* USBL Acoustic Latency: USBL fixes often arrive 1–3 seconds after the acoustic ping was emitted. Keep a ring buffer of past states/IMU packets (~5 seconds) so you can either evaluate $\mathbf{H}_{\text{USBL}}$ at the ping timestamp or propagate the delayed correction forward.

If you'd like, I can provide:
A complete, runnable Python or C++ reference implementation of this exact 15-state filterHow to handle USBL acoustic timestamp delay using state buffering or stochastic cloningHow to add a depth/pressure sensor measurement update to lock down vertical (Z-axis) drift

