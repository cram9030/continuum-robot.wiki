# Continuum Model

For the model we will be using an Euler-Bernoulli beam model. This is a bit of a deviation from what the more traditional continuum robotics for medical devices tends to use which is the Cosserat Theory. [[1](https://pmc.ncbi.nlm.nih.gov/articles/PMC9231641/#FD6),[2](https://arxiv.org/pdf/1702.03660)] This decision seems to stem primarily from computational reasons with the apparent origin of adoption being for computer rendering os catheters.[[3](https://igl.ethz.ch/projects/cosserat-rods/CosseratRods-SCA2018.pdf)] The goal here is not necessarily the realistic rendering but the creation of a model to be used for control. The first consideration that is needed is the number of states and the nonlinearity that is used in the control structure. Mathematically, there should not be a difference in the number of states between the two solutions, though, like any discrete solution, the spatial size of the discrete states does matter quite a bit to the accuracy. Even a linear model with enough segments can maintain assumptions about approximately no axial displacement along the neutral access but at the expense of more states. A proper assessment of the correct modeling choice would require making both solutions and testing them with multiple discretizations, but for now, we won't be doing that. Because of this, the selection of the Euler-Bernoulli beam model is one of preference and not necessarily rigor.

Within the Euler-Bernoulli beam model family, there is one primary assumption that separates the nonlinear representation from the linear one. [4,5] First we can start with the shared assumptions, which all center around the cross-section deformation:

1. The cross-plane cross-sections stay perpendicular to the neutral axis.
2. The cross-plane remains a plane.
3. The cross-plane is rigid and therefore does not deform.
4. The cross-plane is always perpendicular to the deformed neutral axis.

Assumptions 1-3 effectively ignore the Poisson effect and any torsional shear, although the model does not generally include torsion. Number 4 instead implies that there are no shear strains. If shear strains were desired to be added, then moving to a Timoshenko-Ehrenfest beam would be the most appropriate. 

This leaves us with the question of whether our problem inherently violates any of those assumptions or is likely to do so in a way that the controller can not easily compensate for. Since most continuum designs use some sort of tendon-based actuation, there is often a central or multiple central backbones that acts as a compression load member and primary support with disks placed along that axis to create moment arms for the tendons to pull from, with some addition support members between the disks. In this form factor the disks essentially enforce all four primary assumptions by being more rigid than anything else in the robot. 

What about some of the other designs? Well, multi-backbone designs functionally are the same, with an effective neutral axis just being moved, which leaves the question of concentric tube designs, magnetically actuated designs, and soft robot designs. Of those, the soft robots, especially ones that are pneumatically or hydraulically controlled, will violate every single one of those assumptions in order to do anything useful. The concentric tubes and magnetically actuated designs are probably fine, though. The reason for that is their primary design motivation in both cases is to effectively maximize the robot slenderness ratio by removing any need for actuation internal to the robot with the magnetic actuation coming from the external magnetic field and the concentric tubes coming from what is effectively residual stress and plastic deformation pre-encoded and external twisting/insertion of the tubes. While those two things do not inherently enforce any of the assumptions, the desire to have high slenderness ratios implies wanting to have a self-supporting structure that will be dominated by bending, allowing for the assumptions about the axial loads or shear to be validated essentially by application.

This finally leads us to the discussion of the nonlinearities. This essentially boils down to one assumption that the linear model holds which the nonlinear does not:

* The length of the neutral axis does not change.

This assumption allows the linear model to completely decouple the axial equations from the bending equations. This is also trivially false for large curvitures where the discrete section along the undeformed neutral axis will result in a longer arc length in that segment as the curvature increases. Which results in the ramification that large curvatures can not be effectively modeled. Going back to our discussion of the objectives of the robots those with high slenderness ratios are effectively trying to get something flexible and dexterous to a distant location in a small cross section. This will generally require large curvatures to allow self-support to either reduce damage to the surrounding medium or reduce friction, though things like snakes, which have directional friction for locomotion, will violate this concept. This means that for control purposes, a linear Euler-Bernoulli beam model might be valid for segments of the robot.

## Linear Euler-Bernoulli Beam Model

The model notation for this section is take from Professor Sean Swei's notes from his Spacecraft Dynamics and Control class, with some equations references taken from [4] or [[6](https://en.wikipedia.org/wiki/Euler%E2%80%93Bernoulli_beam_theory)]. While it is not necessary to do the full derivation of the beam model we will anyway for completeness and to potentially help with any additional modeling deviations we want to make to support the continuum robot model in the future. We'll start with Euler-Lagrange equation of motion 

$$\frac{d}{dt}\left(\frac{\partial T}{\partial \dot{\delta}_i} \right) + \frac{\partial U}{\partial \delta_i} = F_i$$

where $i$ is the finite element section, $F$ is the generalized forces applied in that section, $\delta$ is the state vector for the finite element section $\delta = \left[ w_i,\frac{dw_i}{dx},w_{i+1},\frac{dw_{i+1}}{dx} \right]$ and $T$ is the kinetic energy defined by

$$T = \frac{\rho A}{2} \int_{x_a}^{x_b} \dot{w}(x)^2 dx $$

where $\rho$ is the density of the material of the robot in the finite element section, $A$ is the cross sectional area, $x_a$ is the start of the finite element section, $x_b$ is the end of the finite element section, and $\dot{w}(x)$ is the displacement of the beam in the Z direction. The potential energy is calculated by

$$U = \frac{EI}{2}\int_{x_a}^{x_b}\frac{d^2w}{dx^2}dx$$

where $E$ is the modulus of elasticity, $I$ is the area moment of inertia, and $\frac{d^2w}{dx^2}$ is the second spatial derivative of the displacement with respect to the beam displacement.

The displacement over the section of the beam $i$ can be interpolated by using a hermite cubic functions, resulting in, 

$$w(\bar{x}) = f_1(x)w_{i} + f_2(x)\Theta_i+f_3(x)w_{i+1}+f_4(x)\Theta_{i+1}$$

where $\bar{x}$ is the local finite element coordinate such that $\bar{x} = x-x_a$, $i$ is the current segment, $\Theta = \frac{dw}{dx}$, and the definitions of the Hermite cubic are shown below.

$$\begin{matrix}f_1(\bar{x}) = 1+2\left(\frac{\bar{x}}{L} \right)^3-3 \left(\frac{\bar{x}}{L} \right)^2\\
f_2(\bar{x}) = -x + 2\frac{\bar{x}^2}{L}-\frac{x^\bar{3}}{L^2}\\
f_3(\bar{x}) = 3\left(\frac{\bar{x}}{L} \right)^2 - 2\left(\frac{\bar{x}}{L} \right)^3 \\
f_4(\bar{x}) = -\frac{\bar{x}^3}{L^2} + \frac{\bar{x}^2}{L}
\end{matrix}$$

where $L = x_b-x_a$. Before continuing on it is worth explaining that the slope of displacement under a small angle approximation is equal to the angle because $sin(\Theta) \approx \Theta = \frac{dw}{dx}$. To continue we will also need to establish the partial derivatives of hermite cubic with respect to x.

$$\begin{matrix}
\frac{df_1(\bar{x})}{dx} = -\frac{6}{L}\frac{\bar{x}}{L}\left(1 - \frac{\bar{x}}{L} \right)\\
\frac{df_2(\bar{x})}{dx} = -\left(1+3\left(\frac{\bar{x}}{L} \right)^2 -4\frac{\bar{x}}{L} \right)\\
\frac{df_3(\bar{x})}{dx} = \frac{6}{\bar{x}}\frac{\bar{x}}{L}\left(1 - \frac{\bar{x}}{L} \right)\\
\frac{df_4(\bar{x})}{dx} = -\frac{\bar{x}}{L}\left(3\frac{\bar{x}}{L}-2 \right)
\end{matrix}$$

and

$$\begin{matrix}
\frac{d^2f_1(\bar{x})}{dx^2} = -\frac{6}{L^2}\left(1 - 2\frac{\bar{x}}{L} \right)\\
\frac{d^2f_2(\bar{x})}{dx^2} = -\frac{2}{L}\left(3\frac{\bar{x}}{L}-2 \right)\\
\frac{d^2f_3(\bar{x})}{dx^2} = \frac{6}{L^2}\left(1 - 2\frac{\bar{x}}{L} \right)\\
\frac{d^2f_4(\bar{x})}{dx^2} = -\frac{2}{L}\left(3\frac{\bar{x}}{L}-2 \right)
\end{matrix}$$

These can then be substituted into the Euler-Lagrange equation results in

$$M\ddot{\delta}+K\delta=F(t)$$

where,

$$M_{jk} = \rho A \int_0^L f_j(\bar{x})f_k(\bar{x})d\bar{x}$$

and

$$K_{jk} = EI\int_0^L \frac{d^2f_j(\bar{x})}{d\bar{x}^2}\frac{d^2f_k(\bar{x})}{d\bar{x}^2}d\bar{x}$$

by populating $M$ and $K$ the section matrices each section of a larger structural matrix results in

$$M^i = \frac{\rho_i A_i L_i}{420}\begin{bmatrix}
156&-22L&54&13L\\
-22L&4L^2&-13L&-3L^2\\
54&-13L&156&22L\\
13L&-3L^2&22L&4L^2
\end{bmatrix}$$

and

$$K^i = \frac{E_iI_i}{L_i} \left[\begin{matrix}
\frac{12}{L^2}&-\frac{6}{L}&\frac{-12}{L^2}&-\frac{6}{L}\\
-\frac{6}{L}&4&\frac{6}{L}&2\\
\frac{-12}{L^2}&\frac{6}{L}&\frac{12}{L^2}&\frac{6}{L}\\
-\frac{6}{L}&2&\frac{6}{L}&4
\end{matrix} \right]$$

The superscript for the matrices is used to make the assembly notion easier. These sections can be assembled together with other finite element sections to create the full beam model as shown below for a two-section beam prior to the application of the boundary conditions.

$$M = \begin{bmatrix}
M_{11}^1&M_{12}^1&M_{13}^1&M_{14}^1 &0&0\\
M_{21}^1&M_{22}^1&M_{23}^1&M_{24}^1 &0&0\\
M_{31}^1&M_{32}^1&M_{33}^1+M_{11}^2&M_{34}^1+M_{12}^2 &M_{13}^2&M_{14}^2\\
M_{41}^1&M_{42}^1&M_{43}^1+M_{21}^2&M_{44}^1+M_{22}^2 &M_{23}^2&M_{24}^2\\
0&0&M_{31}^2&M_{32}^2&M_{33}^2&M_{34}^2\\
0&0&M_{31}^2&M_{32}^2&M_{33}^2&M_{34}^2\\
\end{bmatrix}$$

and

$$K = \begin{bmatrix}
K_{11}^1&K_{12}^1 &K_{13}^1&K_{14}^1 &0&0\\
K_{21}^1&K_{22}^1 &K_{23}^1&K_{24}^1 &0&0\\
K_{31}^1&K_{32}^1 &K_{33}^1+K_{11}^2&K_{34}^1+K_{12}^2 &K_{13}^2&K_{14}^2\\
K_{41}^1&K_{42}^1 &K_{43}^1+K_{21}^2&K_{44}^1+K_{22}^2 &K_{23}^2&K_{24}^2\\
0&0&K_{31}^2&K_{32}^2&K_{33}^2&K_{34}^2\\
0&0&K_{31}^2&K_{32}^2&K_{33}^2&K_{34}^2\\
\end{bmatrix}$$

and

$$F = \begin{bmatrix}F_1^1\\ 
F_2^1\\ 
F_3^1+F_1^2\\ 
F_4^1+F_2^2\\ 
F_3^2\\ 
F_4^2\end{bmatrix}$$

## Non-Linear Euler-Bernoulli Beam Model

### Variable Definitions

- $u_1, u_2, u_3$: Axial displacements at nodes 1, 2, 3
- $w_1, w_2, w_3$: Transverse displacements at nodes 1, 2, 3
- $\Theta_1, \Theta_2, \Theta_3$: Rotations at nodes 1, 2, 3
- $l$: Element length
- $A_{xx} = EA$: Axial stiffness (Young's modulus × cross-sectional area)
- $D_{xx} = EI$: Bending stiffness (Young's modulus × moment of inertia)

### Shape Functions

#### Linear Shape Functions
$$\psi_1 = 1 - \frac{x}{l}$$

$$\psi_2 = \frac{x}{l}$$

#### Hermite Cubic Shape Functions
$$\phi_1 = 1 - 3\left(\frac{x}{l}\right)^2 + 2\left(\frac{x}{l}\right)^3$$

$$\phi_2 = -x\left(1 - \frac{x}{l}\right)^2$$

$$\phi_3 = 3\left(\frac{x}{l}\right)^2 - 2\left(\frac{x}{l}\right)^3$$

$$\phi_4 = -x\left(-\frac{x}{l} + \frac{x^2}{l^2}\right)$$

#### Transverse Displacement Interpolation
$$w = \phi_1 w_1 + \phi_2 \Theta_1 + \phi_3 w_2 + \phi_4 \Theta_2$$

$$\frac{dw}{dx} = -\Theta_1(1 - \frac{x}{l})^2 + 2\Theta_1\frac{x(1 - \frac{x}{l})}{l} - \Theta_2 x(-\frac{1}{l} + \frac{2x}{l^2}) - \Theta_2(-\frac{x}{l} + \frac{x^2}{l^2}) + w_1(-\frac{6x}{l^2} + \frac{6x^2}{l^3}) + w_2(\frac{6x}{l^2} - \frac{6x^2}{l^3})$$

### Shape Function Derivatives

#### First Derivatives
$$\frac{d\psi_1}{dx} = -\frac{1}{l}$$

$$\frac{d\psi_2}{dx} = \frac{1}{l}$$

$$\frac{d\phi_1}{dx} = -\frac{6x}{l^2} + \frac{6x^2}{l^3}$$

$$\frac{d\phi_2}{dx} = -(1 - \frac{x}{l})^2 + \frac{2x(1 - \frac{x}{l})}{l}$$

$$\frac{d\phi_3}{dx} = \frac{6x}{l^2} - \frac{6x^2}{l^3}$$

$$\frac{d\phi_4}{dx} = \frac{x(2l - 3x)}{l^2}$$

#### Second Derivatives
$$\frac{d^2\phi_1}{dx^2} = -\frac{6}{l^2} + \frac{12x}{l^3}$$

$$\frac{d^2\phi_2}{dx^2} = \frac{4(1 - \frac{x}{l})}{l} - \frac{2x}{l^2}$$

$$\frac{d^2\phi_3}{dx^2} = \frac{6}{l^2} - \frac{12x}{l^3}$$

$$\frac{d^2\phi_4}{dx^2} = \frac{2}{l} - \frac{6x}{l^2}$$

### Linear Stiffness Matrix Components

#### K11 Matrix (Axial-Axial Coupling)
$$K_{11,11} = \frac{A_{xx}}{l}$$

$$K_{11,12} = -\frac{A_{xx}}{l}$$

$$K_{11,21} = -\frac{A_{xx}}{l}$$

$$K_{11,22} = \frac{A_{xx}}{l}$$

### Nonlinear Force Expressions

#### Axial Force at Node 1: $f_1$
$$f_1 = \frac{A_{xx}}{l^2} \left[ l \left( -\Theta_1 \left( 0.0667 \Theta_1 l - 0.0167 \Theta_2 l - 0.05 w_1 + 0.05 w_2 \right) \right. \right.$$

$$\left. + \Theta_2 \left( 0.0167 \Theta_1 l - 0.0667 \Theta_2 l + 0.05 w_1 - 0.05 w_2 \right) + u_1 - u_2 \right)$$

$$\left. + (w_2 - w_1) \left( -0.05 \Theta_1 l - 0.05 \Theta_2 l + 0.6 w_1 - 0.6 w_2 \right) \right]$$

#### Axial Force at Node 2: $f_2$
$$f_2 = \frac{A_{xx}}{l^2} \left[ l \left( \Theta_1 \left( 0.0667 \Theta_1 l - 0.0167 \Theta_2 l - 0.05 w_1 + 0.05 w_2 \right) \right. \right.$$

$$\left. - \Theta_2 \left( 0.0167 \Theta_1 l - 0.0667 \Theta_2 l + 0.05 w_1 - 0.05 w_2 \right) - u_1 + u_2 \right)$$

$$\left. + (w_1 - w_2) \left( -0.05 \Theta_1 l - 0.05 \Theta_2 l + 0.6 w_1 - 0.6 w_2 \right) \right]$$

#### Transverse Force at Node 1: $f_3$
$$f_3 = \frac{0.1}{l^3} \left[ 0.0357 A_{xx} \Theta_1^3 l^3 - 0.107 A_{xx} \Theta_1^2 \Theta_2 l^3 + 1.286 A_{xx} \Theta_1^2 l^2 w_1 - 1.286 A_{xx} \Theta_1^2 l^2 w_2 \right.$$

$$- 0.107 A_{xx} \Theta_1 \Theta_2^2 l^3 + A_{xx} \Theta_1 l^2 u_1 - A_{xx} \Theta_1 l^2 u_2 - 3.857 A_{xx} \Theta_1 l w_1^2$$

$$+ 7.714 A_{xx} \Theta_1 l w_1 w_2 - 3.857 A_{xx} \Theta_1 l w_2^2 + 0.0357 A_{xx} \Theta_2^3 l^3$$

$$+ 1.286 A_{xx} \Theta_2^2 l^2 w_1 - 1.286 A_{xx} \Theta_2^2 l^2 w_2 + A_{xx} \Theta_2 l^2 u_1 - A_{xx} \Theta_2 l^2 u_2$$

$$- 3.857 A_{xx} \Theta_2 l w_1^2 + 7.714 A_{xx} \Theta_2 l w_1 w_2 - 3.857 A_{xx} \Theta_2 l w_2^2$$

$$- 12 A_{xx} l u_1 w_1 + 12 A_{xx} l u_1 w_2 + 12 A_{xx} l u_2 w_1 - 12 A_{xx} l u_2 w_2$$

$$+ 10.286 A_{xx} w_1^3 - 30.857 A_{xx} w_1^2 w_2 + 30.857 A_{xx} w_1 w_2^2 - 10.286 A_{xx} w_2^3$$

$$\left. - 60 D_{xx} \Theta_1 l - 60 D_{xx} \Theta_2 l + 120 D_{xx} w_1 - 120 D_{xx} w_2 \right]$$

#### Moment at Node 1: $f_4$
$$f_4 = 0.0286 A_{xx} \Theta_1^3 l - 0.0107 A_{xx} \Theta_1^2 \Theta_2 l + 0.0107 A_{xx} \Theta_1^2 w_1 - 0.0107 A_{xx} \Theta_1^2 w_2$$

$$+ 0.00714 A_{xx} \Theta_1 \Theta_2^2 l - 0.0214 A_{xx} \Theta_1 \Theta_2 w_1 + 0.0214 A_{xx} \Theta_1 \Theta_2 w_2$$

$$- 0.133 A_{xx} \Theta_1 u_1 + 0.133 A_{xx} \Theta_1 u_2 + 0.129 A_{xx} \Theta_1 \frac{w_1^2}{l} - 0.257 A_{xx} \Theta_1 \frac{w_1 w_2}{l} + 0.129 A_{xx} \Theta_1 \frac{w_2^2}{l}$$

$$- 0.00357 A_{xx} \Theta_2^3 l - 0.0107 A_{xx} \Theta_2^2 w_1 + 0.0107 A_{xx} \Theta_2^2 w_2 + 0.0333 A_{xx} \Theta_2 u_1 - 0.0333 A_{xx} \Theta_2 u_2$$

$$+ 0.1 A_{xx} u_1 \frac{w_1}{l} - 0.1 A_{xx} u_1 \frac{w_2}{l} - 0.1 A_{xx} u_2 \frac{w_1}{l} + 0.1 A_{xx} u_2 \frac{w_2}{l}$$

$$- 0.129 A_{xx} \frac{w_1^3}{l^2} + 0.386 A_{xx} \frac{w_1^2 w_2}{l^2} - 0.386 A_{xx} \frac{w_1 w_2^2}{l^2} + 0.129 A_{xx} \frac{w_2^3}{l^2}$$

$$+ \frac{4 D_{xx} \Theta_1}{l} + \frac{2 D_{xx} \Theta_2}{l} - \frac{6 D_{xx} w_1}{l^2} + \frac{6 D_{xx} w_2}{l^2}$$

#### Transverse Force at Node 2: $f_5$
$$f_5 = \frac{0.1}{l^3} \left[ -0.0357 A_{xx} \Theta_1^3 l^3 + 0.107 A_{xx} \Theta_1^2 \Theta_2 l^3 - 1.286 A_{xx} \Theta_1^2 l^2 w_1 + 1.286 A_{xx} \Theta_1^2 l^2 w_2 \right.$$

$$+ 0.107 A_{xx} \Theta_1 \Theta_2^2 l^3 - A_{xx} \Theta_1 l^2 u_1 + A_{xx} \Theta_1 l^2 u_2 + 3.857 A_{xx} \Theta_1 l w_1^2$$

$$- 7.714 A_{xx} \Theta_1 l w_1 w_2 + 3.857 A_{xx} \Theta_1 l w_2^2 - 0.0357 A_{xx} \Theta_2^3 l^3$$

$$- 1.286 A_{xx} \Theta_2^2 l^2 w_1 + 1.286 A_{xx} \Theta_2^2 l^2 w_2 - A_{xx} \Theta_2 l^2 u_1 + A_{xx} \Theta_2 l^2 u_2$$

$$+ 3.857 A_{xx} \Theta_2 l w_1^2 - 7.714 A_{xx} \Theta_2 l w_1 w_2 + 3.857 A_{xx} \Theta_2 l w_2^2$$

$$+ 12 A_{xx} l u_1 w_1 - 12 A_{xx} l u_1 w_2 - 12 A_{xx} l u_2 w_1 + 12 A_{xx} l u_2 w_2$$

$$- 10.286 A_{xx} w_1^3 + 30.857 A_{xx} w_1^2 w_2 - 30.857 A_{xx} w_1 w_2^2 + 10.286 A_{xx} w_2^3$$

$$\left. + 60 D_{xx} \Theta_1 l + 60 D_{xx} \Theta_2 l - 120 D_{xx} w_1 + 120 D_{xx} w_2 \right]$$

#### Moment at Node 2: $f_6$
$$f_6 = -0.00357 A_{xx} \Theta_1^3 l + 0.00714 A_{xx} \Theta_1^2 \Theta_2 l - 0.0107 A_{xx} \Theta_1^2 w_1 + 0.0107 A_{xx} \Theta_1^2 w_2$$

$$- 0.0107 A_{xx} \Theta_1 \Theta_2^2 l - 0.0214 A_{xx} \Theta_1 \Theta_2 w_1 + 0.0214 A_{xx} \Theta_1 \Theta_2 w_2$$

$$+ 0.0333 A_{xx} \Theta_1 u_1 - 0.0333 A_{xx} \Theta_1 u_2 + 0.0286 A_{xx} \Theta_2^3 l$$

$$+ 0.0107 A_{xx} \Theta_2^2 w_1 - 0.0107 A_{xx} \Theta_2^2 w_2 - 0.133 A_{xx} \Theta_2 u_1 + 0.133 A_{xx} \Theta_2 u_2$$

$$+ 0.129 A_{xx} \Theta_2 \frac{w_1^2}{l} - 0.257 A_{xx} \Theta_2 \frac{w_1 w_2}{l} + 0.129 A_{xx} \Theta_2 \frac{w_2^2}{l}$$

$$+ 0.1 A_{xx} u_1 \frac{w_1}{l} - 0.1 A_{xx} u_1 \frac{w_2}{l} - 0.1 A_{xx} u_2 \frac{w_1}{l} + 0.1 A_{xx} u_2 \frac{w_2}{l}$$

$$- 0.129 A_{xx} \frac{w_1^3}{l^2} + 0.386 A_{xx} \frac{w_1^2 w_2}{l^2} - 0.386 A_{xx} \frac{w_1 w_2^2}{l^2} + 0.129 A_{xx} \frac{w_2^3}{l^2}$$

$$+ \frac{2 D_{xx} \Theta_1}{l} + \frac{4 D_{xx} \Theta_2}{l} - \frac{6 D_{xx} w_1}{l^2} + \frac{6 D_{xx} w_2}{l^2}$$

### Multi-Element Assembly Forces

#### Combined Axial Force: $f_{21}$
For elements connected at node 2-1:

$$f_{21} = \frac{A_{xx}}{l^2} \left[ l \left( \Theta_1 (0.0667 \Theta_1 l - 0.0167 \Theta_2 l - 0.05 w_1 + 0.05 w_2) \right. \right.$$

$$- \Theta_2 (0.0167 \Theta_1 l - 0.0667 \Theta_2 l + 0.05 w_1 - 0.05 w_2)$$

$$- \Theta_2 (0.0667 \Theta_1 l - 0.0167 \Theta_2 l - 0.05 w_1 + 0.05 w_2)$$

$$+ \Theta_3 (0.0167 \Theta_1 l - 0.0667 \Theta_2 l + 0.05 w_1 - 0.05 w_2)$$

$$\left. - u_1 + 2u_2 - u_3 \right)$$

$$\left. + (w_1 - 2w_2 + w_3)(-0.05 \Theta_1 l - 0.05 \Theta_2 l + 0.6 w_1 - 0.6 w_2) \right]$$

### Connected Transverse Force: $f_{53}$
For multi-element transverse force at node connection:

$f_{53} = \frac{0.1}{l^3} \left[ -0.0357 A_{xx} \Theta_1^3 l^3 + 0.143 A_{xx} \Theta_1^2 \Theta_2 l^3 - 0.0357 A_{xx} \Theta_1^2 \Theta_3 l^3 \right.$

$- 1.286 A_{xx} \Theta_1^2 l^2 w_1 + 1.714 A_{xx} \Theta_1^2 l^2 w_2 - 0.429 A_{xx} \Theta_1^2 l^2 w_3$

$+ 0.0357 A_{xx} \Theta_1 \Theta_2^2 l^3 - 0.0714 A_{xx} \Theta_1 \Theta_2 \Theta_3 l^3$

$+ 0.857 A_{xx} \Theta_1 \Theta_2 l^2 w_1 - 0.857 A_{xx} \Theta_1 \Theta_2 l^2 w_2$

$- A_{xx} \Theta_1 l^2 u_1 + 2 A_{xx} \Theta_1 l^2 u_2 - A_{xx} \Theta_1 l^2 u_3$

$+ 3.857 A_{xx} \Theta_1 l w_1^2 - 10.286 A_{xx} \Theta_1 l w_1 w_2 + 2.571 A_{xx} \Theta_1 l w_1 w_3$

$+ 6.429 A_{xx} \Theta_1 l w_2^2 - 2.571 A_{xx} \Theta_1 l w_2 w_3 - 0.0714 A_{xx} \Theta_2^3 l^3$

$+ 0.0357 A_{xx} \Theta_2^2 \Theta_3 l^3 - 1.286 A_{xx} \Theta_2^2 l^2 w_1 + 1.714 A_{xx} \Theta_2^2 l^2 w_2$

$- 0.429 A_{xx} \Theta_2^2 l^2 w_3 + 0.857 A_{xx} \Theta_2 \Theta_3 l^2 w_1 - 0.857 A_{xx} \Theta_2 \Theta_3 l^2 w_2$

$- A_{xx} \Theta_2 l^2 u_1 + 2 A_{xx} \Theta_2 l^2 u_2 - A_{xx} \Theta_2 l^2 u_3$

$+ 2.571 A_{xx} \Theta_2 l w_1^2 - 7.714 A_{xx} \Theta_2 l w_1 w_2 + 2.571 A_{xx} \Theta_2 l w_1 w_3$

$+ 5.143 A_{xx} \Theta_2 l w_2^2 - 2.571 A_{xx} \Theta_2 l w_2 w_3 - 1.286 A_{xx} \Theta_3 l w_1^2$

$+ 2.571 A_{xx} \Theta_3 l w_1 w_2 - 1.286 A_{xx} \Theta_3 l w_2^2 + 12 A_{xx} l u_1 w_1 - 12 A_{xx} l u_1 w_2$

$- 24 A_{xx} l u_2 w_1 + 24 A_{xx} l u_2 w_2 + 12 A_{xx} l u_3 w_1 - 12 A_{xx} l u_3 w_2$

$- 10.286 A_{xx} w_1^3 + 41.143 A_{xx} w_1^2 w_2 - 10.286 A_{xx} w_1^2 w_3 - 51.429 A_{xx} w_1 w_2^2$

$+ 20.571 A_{xx} w_1 w_2 w_3 + 20.571 A_{xx} w_2^3 - 10.286 A_{xx} w_2^2 w_3$

$\left. + 60 D_{xx} \Theta_1 l - 60 D_{xx} \Theta_3 l - 120 D_{xx} w_1 + 240 D_{xx} w_2 - 120 D_{xx} w_3 \right]$

### Connected Moment: $f_{64}$
For multi-element moment at node connection:

$f_{64} = -0.00357 A_{xx} \Theta_1^3 l + 0.0357 A_{xx} \Theta_1^2 \Theta_2 l - 0.00357 A_{xx} \Theta_1^2 \Theta_3 l$

$- 0.0107 A_{xx} \Theta_1^2 w_1 + 0.0143 A_{xx} \Theta_1^2 w_2 - 0.00357 A_{xx} \Theta_1^2 w_3$

$- 0.0179 A_{xx} \Theta_1 \Theta_2^2 l + 0.00476 A_{xx} \Theta_1 \Theta_2 \Theta_3 l$

$- 0.0143 A_{xx} \Theta_1 \Theta_2 w_1 + 0.00714 A_{xx} \Theta_1 \Theta_2 w_2 + 0.00714 A_{xx} \Theta_1 \Theta_2 w_3$

$- 0.00714 A_{xx} \Theta_1 \Theta_3 w_1 + 0.00714 A_{xx} \Theta_1 \Theta_3 w_2$

$+ 0.0333 A_{xx} \Theta_1 u_1 - 0.167 A_{xx} \Theta_1 u_2 + 0.133 A_{xx} \Theta_1 u_3$

$+ 0.0857 A_{xx} \Theta_1 \frac{w_1 w_2}{l} - 0.0857 A_{xx} \Theta_1 \frac{w_1 w_3}{l} - 0.0857 A_{xx} \Theta_1 \frac{w_2^2}{l} + 0.0857 A_{xx} \Theta_1 \frac{w_2 w_3}{l}$

$+ 0.0310 A_{xx} \Theta_2^3 l - 0.00357 A_{xx} \Theta_2^2 \Theta_3 l + 0.00357 A_{xx} \Theta_2^2 w_1$

$- 0.00714 A_{xx} \Theta_2^2 w_2 + 0.00357 A_{xx} \Theta_2^2 w_3 - 0.00714 A_{xx} \Theta_2 \Theta_3 w_1 + 0.00714 A_{xx} \Theta_2 \Theta_3 w_2$

$- 0.133 A_{xx} \Theta_2 u_1 + 0.167 A_{xx} \Theta_2 u_2 - 0.0333 A_{xx} \Theta_2 u_3$

$+ 0.171 A_{xx} \Theta_2 \frac{w_1^2}{l} - 0.343 A_{xx} \Theta_2 \frac{w_1 w_2}{l} + 0.171 A_{xx} \Theta_2 \frac{w_2^2}{l}$

$+ 0.1 A_{xx} u_1 \frac{w_1}{l} - 0.1 A_{xx} u_1 \frac{w_2}{l} - 0.1 A_{xx} u_3 \frac{w_1}{l} + 0.1 A_{xx} u_3 \frac{w_2}{l}$

$- 0.129 A_{xx} \frac{w_1^3}{l^2} + 0.257 A_{xx} \frac{w_1^2 w_2}{l^2} + 0.129 A_{xx} \frac{w_1^2 w_3}{l^2} - 0.129 A_{xx} \frac{w_1 w_2^2}{l^2}$

$- 0.257 A_{xx} \frac{w_1 w_2 w_3}{l^2} + 0.129 A_{xx} \frac{w_2^2 w_3}{l^2}$

$+ \frac{2 D_{xx} \Theta_1}{l} + \frac{8 D_{xx} \Theta_2}{l} + \frac{2 D_{xx} \Theta_3}{l} - \frac{6 D_{xx} w_1}{l^2} + \frac{6 D_{xx} w_3}{l^2}$

## Dynamic System of Equations

### Linear Euler-Bernoulli
$$M\ddot{x} = -Kx-C\dot{x}+F$$

where $x=[w_1,\theta_1,\cdots,w_n,theta_n]^T$. By multiplying by the inverted mass matrix, we get

$$\ddot{x} = -M^{-1}Kx-M^{-1}C\dot{x}+M^{-1}F$$

which can then be rearranged into 

$$\dot{X} = \begin{bmatrix}0&I \\
-M^{-1}K&-M^{-1}C \end{bmatrix}X + 
\begin{bmatrix}0 \\
 M^{-1} \end{bmatrix}F$$

where $X = [x,\dot{x}]^T$. Then the matrices can be defined to simplify into the common representation of a linear time-invariant system

$$\dot{X} = AX+BU$$

where, $U = F$, and

$$ A = \begin{bmatrix} 0&I\\
-M^{-1}K&-M^{-1}C \end{bmatrix}$$

$$B = \begin{bmatrix}0\\
M^{-1} \end{bmatrix}$$

### Nonlinear Euler-Bernoulli
The nonlinear euler-bernoulli takes the same general pattern as the linear but with the generic function instead of the linear matrix

$$M\ddot{x} = -k(x)+F$$

where $k(x)$ is the stiffness function as shown from the non-linear euler bernoulli section. 

$$\ddot{x} = -M^{-1}k(x) + M^{-1}F$$

which can be rearranged to

$$\dot{X} = \begin{bmatrix}0&I\\
-M^{-1}k(x)&0 \end{bmatrix} \begin{bmatrix}0\\
\dot{x} \end{bmatrix} + \begin{bmatrix} 0\\
M^{-1}\end{bmatrix}F$$

this can be adjusted to be more reminiscent of the common robot control equations by defining a new function $k_l(x)$, which simply groups the states into coefficients that can be more easily represented in a matrix multiplication form and is useful for various types of control systems.

$$\dot{X} = \begin{bmatrix}0&I\\
-M^{-1}k_l(x)&0 \end{bmatrix}X + \begin{bmatrix} 0\\
M^{-1}\end{bmatrix}F$$

### Fluid Damping
We start with the drag equation

$$F_d = \frac{1}{2}C_d\rho Au^2$$

where, $F_d$ is the drag force, $C_d$ is the coefficient of drag ($\approx 0.82$ for cylinders which are likely to use in this case), $\rho$ is the density of the medium that the object is passing through ($\approx 1.293 \frac{kg}{m3}$ for air and $\approx 1060 \frac{kg}{m^3} for human blood$), A is cross sectional area, and u is the speed the object is moving through the fluid. We need to adapt it a little for our uses. By assuming that the root of the continuum robot is not moving or is much much slower than the robot itself, we can use the displacement of the beam model as the velocity.

$$F_d = -\frac{1}{2}C_d\rho A\dot{w}|\dot{w}|$$

### Combined Model
The linear and nonlinear can be combined to allow for the mixing of models and representation. To start, we will use the element-level definitions of stiffness $K_i$ for the linear and $k_i(x_i)$ for the nonlinear. To help distinguish node and segment, the nodes will be defined as $j$, and the segment will be defined as $i$. These are related in that $j = i \% 2 + i$. We will start with an example of two segments to define the interactions, where the first segment is linear and the second segment is nonlinear. 

$$\begin{bmatrix}F_y^j\\ 
M_y^j\\
F_x^{j+1}\\
F_y^j+F_y^{j+1}\\ 
M_y^j+M_y^{j+1}\\ 
F_x^{j+2}\\ 
F_y^{j+2}\\
M_y^{j+2}\\
\end{bmatrix} = \begin{bmatrix}
K_{11}^j&K_{12}^j &0&K_{13}^{j+1}&K_{14}^{j+1} &0&0\\
K_{21}^j&K_{22}^j &0&K_{23}^{j+1}&K_{24}^{j+1} &0&0\\
0&0&0&0&0&0&0\\
K_{31}^{j+1}&K_{32}^{j+1} &0&K_{33}^{j+1}&K_{34}^{j+1} &0&0\\
K_{41}^{j+1}&K_{42}^{j+1} &0&K_{43}^{j+1}&K_{44}^{j+1} &0&0\\
0&0&0&0&0&0&0\\
0&0&0&0&0&0&0\\
0&0&0&0&0&0&0\\
\end{bmatrix} \begin{bmatrix}x_j\\
x_{j+1}\\
x_{j+2}\end{bmatrix} + \begin{bmatrix} 0\\
0\\
f_1(x_{j+1},x_{j+2})\\
f_3(x_{j+1},x_{j+2})\\
f_4(x_{j+1},x_{j+2})\\
f_2(x_{j+1},x_{j+2})\\
f_5(x_{j+1},x_{j+2})\\
f_6(x_{j+1},x_{j+2})
\end{bmatrix}
$$


## Refrences
[1]: Dupont, Pierre E., et al. "Continuum robots for medical interventions." Proceedings of the IEEE 110.7 (2022): 847-870.

[2]: Renda, Federico, et al. "Discrete Cosserat approach for soft robot dynamics: A new piece-wise constant strain model with torsion and shears." 2016 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS). IEEE, 2016.

[3] Soler, Carlota, Tobias Martin, and Olga Sorkine‐Hornung. "Cosserat rods with projective dynamics." Computer Graphics Forum. Vol. 37. No. 8. 2018.

[4] Reddy, Junuthula Narasimha. An introduction to the finite element method. Vol. 3. New York: McGraw-Hill, 2005.

[5] Reddy, Junuthula Narasimha. An Introduction to Nonlinear Finite Element Analysis Second Edition: with applications to heat transfer, fluid mechanics, and solid mechanics. OUP Oxford, 2014.

[6] https://en.wikipedia.org/wiki/Euler%E2%80%93Bernoulli_beam_theory