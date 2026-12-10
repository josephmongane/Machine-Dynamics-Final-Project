# Model notes (Subagent A, `skate.ipynb`)

**Run status: COMPLETE** (t = 0 to 1.2 s, dt = 5e-4, 2401 rows in `traj.csv`). Notebook wall time about 21 s: symbolic setup about 18 s, simulation 0.5 s.

**First ground impact is a tail point:** id 6 (tail tip bottom) at t = 0.0399 s. The expected time in `param_notes.md` is 0.0405 s.

**Impacts (906 in total, condensed):** (0.0399, 6); (0.1327, 12); (0.1784, 11); (0.2276, 4); id 11 from 0.2283 to 0.2555 (77 steps); id 12 from 0.2557 to 0.2655 (29 steps); (0.2660, 2); (0.2660, 12); (0.2747, 11); (0.2855, 4); (0.2859, 11); (0.3651, 4); (0.3918, 11). From 0.4148 to 0.6770: chatter, with id 4 ×522, id 11 ×149, id 15 ×96 and id 2 ×1. The foot slides from the deck (11) onto the nose (15) at about 0.475 s while the front wheel (4) rests on the ground. After that, the front wheel bounces elastically about every 19–40 ms (id 4 ×13, id 2 ×2) until tf.

**Foot on board:** foot 2 lands on the deck at t = 0.1327 s (id 12, plastic), close to the 0.141 s estimate. It stays in contact until t = 0.5205 s (0.39 s) and slides forward from x_AB ≈ 0 to the nose tip. Foot contacts retrigger in resting contact: 293 of the 776 steps in that span (38%) have a foot impact, with long stretches near 100%. This is expected. The minimum foot φ while in contact is −1.2 mm, so it does not sink into the board. The plastic loss is 16.40 J in total. The foot leaves the nose at 0.52 s. The model has no foot–ground contact, so the foot's bottom passes below y = 0 at t ≈ 0.66 s, and y_B = −2.1 m at tf.

**Results:** peak y_A = 0.247 m at t = 0.1325 s, just as the foot lands. Hang time (first tail strike to the next ground impact) = 0.1876 s, from 0.0399 to 0.2276 s. This is also the longest gap between ground impacts. H stays constant at 10.984 J after the foot leaves.

**Changes to the model:**
- Ground impacts (1–10) are elastic and foot impacts (11–16) are plastic, as in the brief. A foot contact can retrigger without separating when φ ≤ 0 and J·q̇ < 0, limited to φ > −0.01 m so that a foot far below the board is ignored.
- **New in this run:** the same end-of-step retrigger also covers ground contacts 1–10, using the elastic law. Previously the front wheel (id 4) bounced at 0.47475 s and was disarmed with φ ≈ 1e-15. A plastic foot impact (id 15) 30 µs later drove it back down. Because the wheel only re-armed once φ > 1e-9, it then sank 25 mm into the ground. The worst ground φ is now −0.56 mm. Only foot impacts count toward the plastic loss.

**Implementation notes:** impacts at a crossing are bisected to 1e-12 s. A ground contact re-arms once φ > 1e-9 m or it leaves its active range. `impact_id` holds the first impact of each step.
