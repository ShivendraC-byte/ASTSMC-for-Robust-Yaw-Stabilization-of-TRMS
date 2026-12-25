# ASTSMC theory and stability notes

This page explains the yaw-channel model and adaptive super-twisting design used in the paper. It condenses the derivation for readability; the published paper contains the complete presentation.

## 1. Yaw-channel model

Let \(\rho\) be yaw angle, \(\omega=\dot\rho\) yaw angular velocity, and \(\tau_2\) tail-motor torque. The reduced yaw model is

\[
\begin{aligned}
\dot\rho &= \omega,\\
\dot\omega &= \frac{a_2\tau_2^2+b_2\tau_2-B_{1\rho h}\omega}{I_2},\\
\dot\tau_2 &= -\frac{T_{20}}{T_{21}}\tau_2+\frac{k_2}{T_{21}}u.
\end{aligned}
\]

The first equation is yaw kinematics, the second describes the nonlinear yaw mechanics with friction, and the third models tail-motor dynamics. The included MATLAB scripts use the reduced yaw-only model and set pitch-side contributions to zero. They do not represent the complete coupled pitch-yaw TRMS.

The supplied script values are:

| Parameter | Value | Role |
| --- | ---: | --- |
| \(I_2\) | 0.02 | Yaw-axis inertia |
| \(a_2, b_2\) | 0.02, 0.09 | Nonlinear motor-torque coefficients |
| \(B_{1\rho h}\) | 0.1 | Yaw friction coefficient |
| \(k_2\) | 0.8 | Tail-motor gain |
| \(T_{20},T_{21}\) | 1, 1 | Tail-motor time-constant terms |

## 2. Tracking error and sliding surface

For desired reference \(r(t)\), define

\[
e_1=\rho-r,\qquad e_2=\dot\rho-\dot r.
\]

The sliding variable includes position error, rate error, and actuator torque:

\[
s=N_{h1}e_1+N_{h2}e_2+N_{h2}\tau_2,
\qquad N_{h1}=9,\quad N_{h2}=6.
\]

Including \(\tau_2\) makes actuator dynamics part of the sliding design. Differentiating \(s\), substituting the plant, and collecting known dynamics and unmodelled effects gives the matched form

\[
\dot{s}=a_s(t)+B_su+\Delta(t),\qquad
B_s=\frac{N_{h2}k_2}{T_{21}},\qquad |\Delta(t)|\leq\delta_{\max}.
\]

Here \(a_s(t)\) groups the nominal plant and reference terms, while \(\Delta(t)\) represents matched uncertainty and disturbance.

For this reduced model, the nominal term expands to

\[
a_s=N_{h1}e_2+N_{h2}\left(\frac{a_2\tau_2^2+b_2\tau_2-B_{1\rho h}\omega}{I_2}-\ddot r\right)
-N_{h2}\frac{T_{20}}{T_{21}}\tau_2.
\]

## 3. Reaching law and adaptive super-twisting term

Use the boundary-layer saturation

\[
\operatorname{sat}(x)=
\begin{cases}
x,& |x|\leq 1,\\
\operatorname{sgn}(x),& |x|>1.
\end{cases}
\]

The super-twisting contribution is

\[
v_{ST}=\beta_1(t)|s|^{1/2}\operatorname{sgn}(s)
       +\beta_2(t)\operatorname{sgn}(s).
\]

The paper's nominal control law is

\[
u=-\frac{a_s(t)+\rho_1s+\rho_2\operatorname{sat}(s/\phi)+v_{ST}}{B_s},
\qquad \rho_1,\rho_2>0,\quad \phi>0.
\]

With the matched model, the corresponding closed-loop sliding dynamics are

\[
\dot{s}=-\rho_1s-\rho_2\operatorname{sat}(s/\phi)
-\beta_1|s|^{1/2}\operatorname{sgn}(s)
-\beta_2\operatorname{sgn}(s)+\Delta(t).
\]

The adaptive gains follow

\[
\dot{\beta}_i=\frac{|s|-b_{mi}^{2}\beta_i}{\alpha_i},
\qquad \alpha_i>0,\quad b_{mi}>0,\quad i\in\{1,2\}.
\]

When \(|s|\) is large, the update raises the gains; near the sliding surface, the leakage term reduces them. The implementation also clips gains to preset bounds and limits the control signal.

The script configuration is \(\rho_1=4\), \(\rho_2=1.7\), \(\phi=0.01\), \(\alpha_1=\alpha_2=1.5\), and \(b_{m1}=b_{m2}=1\). The gain bounds are 0.01 and 10; the super-twisting term is clipped to \(\pm30\), and control voltage to \(\pm12\) V.

## 4. Lyapunov argument

Choose

\[
V(s)=\frac{1}{2}s^2.
\]

Using \(|\Delta|\leq\delta_{\max}\) gives

\[
\dot V\leq-\rho_1s^2
-\rho_2s\operatorname{sat}(s/\phi)
-\beta_1|s|^{3/2}
-(\beta_2-\delta_{\max})|s|.
\]

Since \(s\operatorname{sat}(s/\phi)\geq0\), those reaching-law terms are non-positive. If \(\beta_1>0\) and \(\beta_2>\delta_{\max}\), then for \(s\ne0\), \(\dot V<0\). In particular,

\[
\dot V\leq-\beta_1|s|^{3/2}
=-2^{3/4}\beta_1 V^{3/4}.
\]

If \(\beta_1(t)\geq\beta_{1,\min}>0\) and \(\beta_2(t)>\delta_{\max}\) during the reaching interval, then

\[
\dot V\leq-2^{3/4}\beta_{1,\min}V^{3/4},
\qquad T_r\leq\frac{2\sqrt{|s(0)|}}{\beta_{1,\min}}.
\]

This bound is conditional on the robust gain exceeding the disturbance bound. The practical implementation uses finite gain limits, actuator saturation, and a nonzero boundary layer. Under those conditions, the source analysis describes convergence to a small neighborhood with bounded signals, rather than ideal exact convergence. Gain adaptation alone does not remove the need to state or verify the gain-dominance condition for this inequality.

## 5. Connection to the supplied MATLAB scripts

The step and sine scripts use \(N_{h1}=[9,6]\), \(N_{h2}=6\), forward Euler integration with \(T_s=0.001\) s, a 60 s horizon, and control-voltage clipping at \(\pm12\) V. The scripts calculate the super-twisting contribution and the reaching terms directly from their workspace variables.

The analytical control law above includes the nominal drift term \(a_s(t)\). The supplied scripts implement a reduced yaw simulation and do not calculate that full drift-cancellation term as a separate expression. Treat the derivation and scripts as related parts of the project, not as identical implementations of every algebraic term.

## 6. Reported simulation metrics

The published paper reports \(0.046144\) rad RMSE and \(6.237\) s settling time for a 0.5 rad step, with no overshoot reported. For the 1 rad, 0.05 Hz sinusoidal reference, it reports \(0.155135\) rad RMSE and a peak error of \(13.81^\circ\). The full values and supplied plots are in the [results summary](../results/SUMMARY.md).
