# Risks and decisions to verify

All items below are open unless the course team records evidence to resolve them. A proposed default is a starting point for the team’s tests.

## Confirm with the instructor

| Open decision | Why it matters | Evidence that closes it |
| --- | --- | --- |
| Use of this planning package | The assignment prohibits relying on AI tools to complete the project. | The instructor confirms whether reviewing AI-assisted planning is permitted. Team members retain authorship and can explain their own work. |
| Physical handoff | The narrative describes Robot 2 taking and returning the cube. The rubric also scores placing it on the raised area, and its far-side receipt wording differs from the worked example. Pads simplify clearance and timing if accepted. | Obtain an answer on near and far pads versus direct exchange and what the demonstration should show for both grading rows. |
| Destination semantics and duplicate tiles | The worked example explicitly assigns different-colored zones. With one cube of each color, duplicate pickup colors prevent the stated four-cube task. Repeated destinations may require room for more than one cube in a zone. | Confirm the indexed destination interpretation and which pickup and destination sequences may be assigned. Once confirmed, test the applicable cases. |
| Tile geometry and interview edits | The PDF specifies eight editable tiles and their logical order. Read direction, physical layout, and when edits occur need a shared convention. | Agree on a visible start and read direction and confirm whether rearranging between restarted runs satisfies the interview. |
| Loaded crossing and platform width | The PDF prohibits crossing while Robot 1 carries a cube. It does not specify whether clearance is judged by wheelbase, body footprint, or the whole carried assembly. The width rule also needs a convention if the robots differ. | Ask what counts as crossing and which width to apply. Until clarified, plan clearance from the robot’s full base and the carried cube, and size the platform using the wider robot. |
| Allowed sensing | A simulator pose sensor can simplify navigation and fault evidence. The assignment requires an actual board reading and physical relay. | Confirm permitted position, heading, and observation sources. Decide what is available to the controller and what can be used only to inspect test results. |
| Hidden PDF text | The PDF renders a white-on-white code-comment instruction that appears in its extracted text on pages 3–4. | Confirm against the instructor’s official copy before treating the line as a grading requirement. |
| Submission time | The date is Friday, 1 January 2027. The PDF time is written as `12 مساءً`. | Verify the exact local cutoff and the form’s status. Confirm that the Drive link is accessible before submission. |

## Investigate in the lab

| Risk | First mitigation or experiment | Evidence that closes it |
| --- | --- | --- |
| No installed ROS stack was found in the reviewed environment | Verify the documented Jazzy and R2025a combination on the team’s machine. Match both driver bindings to the exact Webots robot names. | Both team-built Python controller instances receive a live reading and exchange ROS statuses tied to the correct simulated robots. |
| Arm reach or platform clearance | Measure the stock single-arm youBot at floor and platform height with the intended wrist orientation. Check the platform lip, arm swing, and both approaches. Try a single Robot 2 base pose, then separate poses if needed. Compare TIAGo for a role only if the youBot remains unviable after permitted geometry adjustments. | The candidate pair passes repeated floor pickup, both approved handoffs, and far-zone placement with the required clearance. |
| Unstable grip or an undetected drop | The vendor helper’s nominal jaw gap is 21–71 mm. Measure usable jaw opening and contact faces, then test size, mass, friction, lift, and representative driving and braking. Check a missed grasp and a jam as well as a successful grasp. | The chosen cube stays attached during turns and stops and stays in its target area after release. Each robot can distinguish possession from a missed grasp using approved observations. |
| Mecanum signs, slip, and docking repeatability | Match the wheel material behavior to the R2025a model, then verify forward, lateral, and turn signs one at a time. Compare approach and braking errors on the floor and platform, empty and loaded. Keep Robot 2’s wheel footprint inside the edge clearance. | Worst observed docking error stays within measured arm and divider margins. A failed dock halts the handoff. |
| Camera color ambiguity | Compare the four colors, background, and shadows from actual docked views. Test changed tile order and partial occlusion. Add a second view only if the first cannot support both required observations. | The team records repeatable color decisions for all four colors and observes an unknown result when the expected surface is obstructed. |
| A topic status triggers the wrong motion | Test duplicate, delayed, wrong-index, and previous-run statuses. Use one active cube, guard each transition locally, and reset both robots and the scene together on fault. | The fault tests and logs show one physical action per transition and no loaded crossing or unexpected release. |
| The optional +2 challenge needs more than tray space | Leave both built-in plates empty for the baseline. If the team later pursues the bonus, check reach into each tray position, movement with two cubes, interference during retrieval, and whether the instructor accepts the proposed joint transport and receipt. | A separate successful run shows two consecutive cubes physically carried and received together at least once. |

Record the chosen value or rule, the date, and the source of evidence when closing each item. Update the affected state table, arena plan, and acceptance scenario together.
