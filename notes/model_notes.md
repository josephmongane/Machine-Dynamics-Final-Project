# Model notes (Subagent A, `skate.ipynb`)

**Run status: COMPLETE** (t = 0 to 1.2 s, dt = 5e-4, 2401 rows in `traj.csv`). Notebook wall time about 24 s: symbolic setup 18 s, simulation 3.5 s.

**First ground impact is a tail point:** id 6 (tail tip) at t = 0.0535 s, after the push ends at 0.03 s. This matches `param_notes.md` (0.0535 s).

**Foot lands while the board is airborne:** id 12 at t = 0.1809 s, when the lowest ground point is 88 mm up. The foot then stays on the board until tf. The landing on the ground happens with the foot aboard: the first ground impact after the strike is id 4 at 0.2578 s. **Hang time = 0.2043 s** (0.0535 to 0.2578 s). Peak y_A = 0.223 m at t = 0.118 s.

**Impacts (9553 events, condensed):** (0.0535, 6); (0.1809, 12); (0.2507, 11); (0.2578, 4); id 11 from 0.2578 to 0.2650 (19 steps); id 12 from 0.2654 to 0.2670 (8 steps); (0.2670, 2); (0.2703, 4); id 11 from 0.2703 to 0.2900 (55 steps); id 12 from 0.2901 to 0.3215 (98 steps); (0.3219, 2). From about 0.34 s to tf the contacts chatter as resting contacts: id 11 ×3977, id 12 ×1812, id 15 ×1672, id 4 ×1684, id 2 ×407 in total. A foot impact fires on 86% of steps from 0.25 to 0.5 s and on more than 99% after 0.5 s. This is expected, because the foot is resting on the board.

**Foot motion:** the foot slides forward on the deck (x_AB goes from 0.04 to 0.28 m by 0.7 s). Its front corner then rides onto the nose kick (id 15) and pushes the board forward. From about 1.0 s the foot is wedged at the deck–nose bend (x_AB ≈ 0.27 m), and the foot and board slide together at 0.36 m/s on the frictionless ground. Both wheels touch the ground, and the wheels chatter elastically on most steps.

**Energy:** push work W = ∫F d(−y_T1) = 0.542 J. The plastic loss at the first foot impact is 0.553 J, and the total plastic loss is 21.59 J. Most of it (about 19.7 J, from 0.25 to 0.30 s) comes from the foot coming to rest as the board lands. H(tf) − H(0) = −21.04 J = W − total plastic loss. Ground impacts conserve H to 1e-14.

**Changes to the model:**
- Ground impacts (1–10) are elastic and foot impacts (11–16) are plastic. Foot and ground contacts retrigger at the end of a step while −0.01 < φ ≤ 0 and J·q̇ < 0. This is unchanged from the previous run.
- **New in this run, active ranges per corner:** each of ids 11–16 is now active only while its own corner's x lies on its surface: deck |x_A| < l2, tail 0 < x_T1 < l3, nose −l3 < x_T2 < 0. Before, the range was tested at the foot center B. So id 15 turned on only once B passed the nose bend, and by then the front corner was already 15 mm inside the nose (φ = −0.015, outside the −0.01 window). It never fired, and the foot sank 31 mm into the nose. Now the worst foot φ is −7.5 mm, at the end, in the concave deck–nose corner where ids 11, 12 and 15 act at once. The worst ground φ is −1e-7 m.
- The summary now also prints W and H(tf) − H(0) on one line.
