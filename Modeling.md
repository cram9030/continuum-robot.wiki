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

The model notation for this section is take from Professor Sean Swei's notes from his Spacecraft Dynamics and Control class, with some equations references taken from [4] or [[6](https://en.wikipedia.org/wiki/Euler%E2%80%93Bernoulli_beam_theory)]. While it is not necessary to do the full derivation of the beam model we will anyway for completeness and to potentially help with any additional modeling deviations we want to make sut support the continuum robot model in the future. We'll start with Euler-Lagrange equation of motion 

$$\frac{d}{dt}\left(\frac{\partial T}{\partial \dot{\delta}_i} \right) + \frac{\partial U}{\partial \delta_i} = F_i$$

where $T$ is the kinetic energy defined by

$$T = \frac{\rho A}{2} \int_{x_a}^{x_b} \dot{w(x)}^2 dx $$

## Non-Linear Euler-Bernoulli Beam Model

## Refrences
[1]: Dupont, Pierre E., et al. "Continuum robots for medical interventions." Proceedings of the IEEE 110.7 (2022): 847-870.

[2]: Renda, Federico, et al. "Discrete Cosserat approach for soft robot dynamics: A new piece-wise constant strain model with torsion and shears." 2016 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS). IEEE, 2016.

[3] Soler, Carlota, Tobias Martin, and Olga Sorkine‐Hornung. "Cosserat rods with projective dynamics." Computer Graphics Forum. Vol. 37. No. 8. 2018.

[4] Reddy, Junuthula Narasimha. An introduction to the finite element method. Vol. 3. New York: McGraw-Hill, 2005.

[5] Reddy, Junuthula Narasimha. An Introduction to Nonlinear Finite Element Analysis Second Edition: with applications to heat transfer, fluid mechanics, and solid mechanics. OUP Oxford, 2014.

[6] https://en.wikipedia.org/wiki/Euler%E2%80%93Bernoulli_beam_theory