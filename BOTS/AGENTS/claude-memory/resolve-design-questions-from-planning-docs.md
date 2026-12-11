---
name: resolve-design-questions-from-planning-docs
description: "On the CANSAT project, settle design ambiguities from the wiki planning documents instead of asking the user"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 5686d72d-de3d-405e-b668-dc35733f9209
  modified: 2026-10-05T22:42:10.862Z
---

On 2026-10-05, during the main-board PCB placement, I asked the user a multiple-choice question about where the RF connector (J4) should go, because two of their instructions conflicted. They dismissed the question and replied "use the planning documents as reference".

**Why:** the answer was already written down. `wiki/flight_computer_connections.md`, `wiki/flight_computer_bom.md`, `wiki/mainboard_placement.md` and `wiki/mainboard_completion.md` record the user's chosen architecture (RF board at the top of the can, main board in the middle, camera at the bottom, Pi on the side, all parts on the front).

**How to apply:** before asking a design question on this project, read those wiki documents and decide from them, then state the decision and its source in the reply. My interpretation: this is about design intent that the documents cover; it is not blanket permission to skip confirmation on destructive or outward-facing actions.
