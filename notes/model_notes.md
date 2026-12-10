# Model notes (Subagent A, `skate.ipynb`)

**Run status: COMPLETE** (t = 0 to 1.2 s, dt = 5e-4, 2401 rows in `traj.csv`). Notebook wall time about 21 s: symbolic setup 18.5 s, simulation 0.1 s.

**First ground impact is a tail point:** id 6 (tail tip bottom) at t = 0.0210 s, which matches the expected 0.0215 s in `param_notes.md`.

**Impacts (t [s], id):** (0.0210, 6), (0.0486, 6), (0.0900, 11), (0.1875, 4), (0.1914, 2), (0.9113, 10), (0.9890, 7), (1.0627, 10).

**Results:**
- Peak y_A = 0.827 m at t = 0.584 s.
- Hang time as defined = 0.0276 s. That is the gap between the first tail strike and the second one (0.0486 s), which happens while the push is still on. The board's longest time off the ground is from 0.1914 s to 0.9113 s, which is 0.72 s.
- Foot 2 first lands on the board at t = 0.0900 s on the deck (id 11), much earlier than the 0.265 s estimate. It bounces off elastically and does not hit the board again.
- There is no foot–ground contact in the model, so foot 2 falls through y = 0. Its bottom goes below the ground at t ≈ 0.76 s, and y_B = -2.71 m at tf.

**Changes to the model:** none. Every formula, contact point and active range is used as the brief gives it.

**Implementation notes:**
- The brief's elastic update is used directly; the mass matrix is constant.
- An impact is applied at the bisected crossing, with a tolerance of 1e-12 s.
- After an impact, a contact can fire again only once φ > 1e-9 m or the contact has left its active range.
- `impact_id` holds the first impact in the step that ends at that row. No step in this run had more than one impact.
