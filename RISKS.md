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
| Arm reach or platform clearance | Measure floor and platform grasp positions for both roles using the same cube. Check platform height, turning envelope, edge clearance, travel pose, and whether the relay robot must change position. Compare the youBot with TIAGo if either role fails. | A candidate pair passes repeated floor pickup, both platform transfers, and far-zone placement with the required clearance. |
| Unstable grip or loose cubes | Test aperture, collision boundaries, mass, friction, jaw limits, lift, and carry separately. Use the smallest practical acceleration that still meets the run. | Each cube stays attached during expected turns and stops and stays in its target area after release. Loss of the cube can be detected with the allowed observations. |
| Mecanum signs, slip, and docking repeatability | Verify forward, lateral, and turn signs with one command at a time. Compare approach errors with and without a cube. Recheck using the permitted sensor feedback. | Worst observed docking error stays within measured arm and divider margins. A failed dock halts the handoff. |
| Camera color ambiguity | Compare the four colors, background, and shadows from actual docked views. Test changed tile order and partial occlusion. Add a second view only if the first cannot support both required observations. | The team records repeatable color decisions for all four colors and observes an unknown result when the expected surface is obstructed. |
| A topic status triggers the wrong motion | Test duplicate, delayed, wrong-index, and previous-run statuses. Use one active cube, guard each transition locally, and reset both robots and the scene together on fault. | The fault tests and logs show one physical action per transition and no loaded crossing or unexpected release. |
| The batching challenge delays the baseline | Test the four-cube single-transfer sequence first. Before committing to the bonus, evaluate whether both robots can retain and transport a pair together in the permitted setup. | A separate successful run shows two consecutive cubes physically carried and received together at least once. |

Record the chosen value or rule, the date, and the source of evidence when closing each item. Update the affected state table, arena plan, and acceptance scenario together.
