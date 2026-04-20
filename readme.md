This repository serves as the accompanying code for a research paper, providing essential resources for reproducing the results presented therein.



Robot Vision Measurement Systems (RVMSs) are increasingly vital in automotive and aerospace manufacturing due to their flexibility and adaptability to complex environments. However, their wider deployment is limited by compounded, multi-source measurement errors. Conventional methods address these errors separately via nonlinear optimization, which is initialization-sensitive, prone to local minima, and often fails to satisfy rigid SE(3) constraints, resulting in insufficient pose-error identification accuracy. To address these limitations, a unified geometric parameter identification framework based on TriGeo-SDP optimization is proposed. The framework simultaneously

identifies robotic kinematic parameters, hand–eye pose errors, and robot–world pose errors. By enforcing point-distance consistency, directional consistency, and rotational orthogonality, the method achieves significantly improved stability and accuracy in pose estimation under multi-pose noise conditions. Furthermore, the parameter identification problem is reformulated as a convex SDP problem. Orthogonality constraints on rotation matrices are enforced, confining the solution to a compact and physically consistent feasible set. Based on the first-order approximated TriGeo model, this formulation enables globally optimal computation of the convexified subproblem within the prescribed feasible domain, while keeping the estimated rotations close to the SO(3) manifold.





1\. The file "simulate\_code.m" can set different noise data and generate corresponding simulated data.

2\. The file "solver\_zwz\_simulate.m" can perform parameter identification on the generated simulated data and output the error after geometric pose error compensation.

3\. "solver\_zwz" is the collected real experimental data and related identification cases.

