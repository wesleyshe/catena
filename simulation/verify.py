"""Check the generated model and render PNGs into renders/.

  .venv/bin/python verify.py

1. meshes/ were exported from the current CAD (../hardware/cad), and the model compiles floating and in the bay
2. each joint turns about the intended axis: anchors/axes, a 30 deg test turn, and the arm mesh
   (pivots centred on the pitch axis, hub centred on the yaw axis, hub top at +48.3 mm)
3. zero gravity + smooth random joint motion: COM stays still, total angular momentum stays ~0
4. no contacts with the chain straight, and none during ../sequences/fold_sequence.csv
5. spin: the Spin command (one axis at a time), the spin-up when folded (skater effect), Stop spin, the tip-turn readout
6. flight options: the IMU output, weighed modules, air drag and the bay
7. offscreen renders: one module, the straight 12-module chain, the L and zig-zag folds
8. the plasma engines: both fitted, masses from the spec, m1_yaw twists the bottom engine, zero-g momentum, a = F/m,
   the two engines' pushes cancel
9. the countdown before a take: the spin and play wait for it, Stop calls it off, Play again starts it afresh
10. a parabola in the bay: the crew member's hands hold it through 1.8 g, let go cleanly at zero g, the turn survives
   the leftover g, it goes limp in the pull-out and lands on the padding
11. setup files: mistakes and keys removed in the flight revamp are refused, Save as then Load gives the same setup,
    every setup and sequence is in order; the control window imports only the stdlib

The checks are in checks/, one file per subject; this file runs them in order. A number (or several) runs just those
sections: .venv/bin/python verify.py 10
"""
import sys

from checks import common, controls, engines, in_flight, model, physics, renders

SECTIONS = [model.check_compile, model.check_axes, physics.check_momentum, model.check_contacts, physics.check_spin,
            in_flight.check_flight, renders.renders, engines.check_engines, controls.check_countdown,
            in_flight.check_flight_parabola, controls.check_setup_files]  # in the order they print, 1 to 11

if __name__ == "__main__":
    picked = [int(a) for a in sys.argv[1:]] or range(1, len(SECTIONS) + 1)
    for k in picked:
        SECTIONS[k - 1]()
    print("\nALL CHECKS PASSED" if not common.failures else f"\n{len(common.failures)} CHECK(S) FAILED")
    raise SystemExit(bool(common.failures))
