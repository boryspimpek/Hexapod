# README pictures

Scripts that make the pictures in [media/](../media/). They are separate from the robot code and need
Fusion 360 with the robot design, plus `matplotlib`, `numpy` and `Pillow`.

1. **Screenshot in Fusion.** Put the legs in the pose the view needs, set `VIEW` in
   [fusion_capture.py](fusion_capture.py) and run it inside Fusion. It writes `diagrams/raw/`
   (not in git). The poses are listed at the top of the script.
2. **Labels.** Draw the axes, segments and angles on the screenshot:

   | Picture | Command |
   |---|---|
   | front view | `python diagrams/draw_views.py front diagrams/raw/front.png media/front_view_3.png` |
   | rear view | `python diagrams/draw_views.py rear diagrams/raw/rear.png media/rear_view_1.png` |
   | top view | `python diagrams/draw_top.py diagrams/raw/top.png media/top_view_1.png` |
   | tibia offset | `python diagrams/draw_tibia_offset.py diagrams/raw/straight.png media/tibia_offset.png` |
   | femur offset | `python diagrams/draw_femur_offset.py diagrams/raw/femur_up.png media/femur_offset.png` |
   | overview | `python diagrams/compose_overview.py` |

3. **Simulator.** Start `python simulator.py`, then `node diagrams/sim_screenshot.mjs` writes
   `media/sim.png` with the robot mid-stride.

The drawing scripts hold the joint positions measured in the model (mm) and place the labels by
pixel, so they expect the Fusion viewport at 1920 x 892 px. If the model changes, update the
geometry at the top of the script.

The 0°/90°/180° arrows show the joint angle returned by IK, the same for every leg. Servo inversion
and trims stay in `robot/config.py`, so the pictures do not go out of date when a servo is remounted.
