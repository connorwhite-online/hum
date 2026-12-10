# Motor arm under a prop: section from physics

`src/arm_section.py` (section), `src/arm_part.py` (printed arm), `src/arm_flow.py` + `src/arm_streams.py` (tunnel run and streamlines).

What sets the section, all from `spec.json`:
- Stiffness: first bending mode >= 546 Hz with the 23.5 g motor and prop at the tip of a clamped 50 mm arm (E 1.9 GPa PA12): I >= 6065 mm^4 on both principal axes, hollow ring with a 1.2 mm SLS wall.
- Swirl: v_theta = Q / (mdot r) puts the wash 9 to 18 deg off the downwash at the arm's radii (12 deg at mid span); the section is canted 11.2 deg.
- Drag: NeuralFoil on a Kulfan shape, cases weighted hover 0.5, cruise (8 m/s, boom 45 deg to the stream) 0.25 + 0.25.
Result: 58 mm chord, 17 mm thick teardrop, 10.8 g (a round tube of the same stiffness: 24.65 mm, 6.9 g).

| | round tube | optimized arm |
|---|---|---|
| Hover wash drag, NeuralFoil at physical Re (N/m) | 3.69 (Cd 1.2, handbook) | 0.29 |
| Cruise cross-flow, two cases (N/m) | about 4.3 | 5.4 / 4.0 (no better than a tube) |
| Loadpath tunnel 2D slice at the Re it resolves (Re 1296 on the thickness), hover (N/m) | 3.69 (Cd 1.22) | 1.21 (3.1x lower) |
| 3D arm under the 3.5 in prop, 0.775 N thrust | not run (tunnel unstable) | 0.107 N = 13.8% of thrust |

Caveats: the tunnel cannot resolve the physical Re (about 4e4 on the chord), where NeuralFoil's laminar bubble drops the blade's drag; at the resolved Re NeuralFoil reads 1.6 N/m for the blade against the tunnel's 1.2, so the 13x hover gain is the surrogate's, the 3.1x is simulated. A first optimizer pass pushed thickness past NeuralFoil's range (t/c 0.5) and read 26x; `arm_section_v1_surrogate_exploit.json` keeps it as the warning. The round-tube 3D run went unstable at every lattice speed down to 0.049. The cruise 3D run is coarse (3.3 mm cell).
