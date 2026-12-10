# Model notes (Subagent A, `skate.ipynb`)

**Run status: COMPLETE** (t = 0 to 1.2 s, dt = 5e-4, 2401 rows in `traj.csv`). Notebook wall time about 20 s: symbolic setup about 18.5 s, simulation 0.2 s.

**First ground impact is a tail point:** id 6 (tail tip bottom) at t = 0.0210 s. The expected time in `param_notes.md` is 0.0215 s.

**Impacts (t [s], id):** (0.0210, 6), (0.0486, 6), (0.0900, 11), (0.3661, 7), (0.7957, 6), (0.9629, 9).

**Foot on board:** foot 2 lands on the deck at t = 0.0900 s (id 11, plastic). That is much earlier than the 0.265 s estimate. It stays in contact for that one impact only. The board is spinning at about -29 rad/s, so it rotates away from the foot straight after the impact. The resting-contact retrigger never fires, so foot contacts do not fire on a large share of steps. The plastic impact removes 49.6 J.

**Results:** peak y_A = 0.693 m, reached at tf (the board is still rising there). Hang time as defined = 0.0276 s, the gap between the two tail strikes during the push. The longest gap between ground impacts is 0.4296 s (0.3661 to 0.7957 s). After the foot lands, the board flips: theta_A reaches about -3.7 rad. The model has no foot–ground contact, so the foot's bottom passes below y = 0 at t ≈ 0.51 s, and y_B = -4.59 m at tf.

**Changes to the model:**
- Ground impacts (1–10) are elastic and foot–board impacts (11–16) are plastic, as the brief gives them.
- A foot contact can also fire at the end of a step without separating first, when φ ≤ 0 and J·q̇ < 0. This retrigger is also limited to φ > -0.01 m. Without that limit, the rule fired spuriously at t = 0.7845 s (ids 15 and 16): the foot entered the nose's x-range while about 3 m below the board, having fallen through the ground.

**Implementation notes:** impacts at a crossing are bisected to 1e-12 s. A ground contact re-arms once φ > 1e-9 m or it leaves its active range. `impact_id` holds the first impact of each step. The plastic energy loss is H⁻ − H⁺ summed over the foot impacts.
