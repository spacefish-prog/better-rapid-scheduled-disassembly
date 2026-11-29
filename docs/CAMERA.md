# How the renderer fits its bursts into DCS's picture

The renderer is a ReShade add-on: it draws the bursts into DCS World's own frame, so they sit in the scene rather than
on top of it.

## 0. Camera

- The hook sends the camera (`LoGetCameraPosition()`) and the model time (`DCS.getModelTime()`) every simulation frame
  over UDP, in step with the frame being drawn.
- The renderer uses that camera, with DCS's field of view, so the bursts line up with DCS's view in the cockpit, in
  external views and in F11.

## 1. Field of view

- The field of view is taken from the frame DCS draws, so zoom and different screen shapes are followed automatically.

## 2. Depth

- The bursts are hidden by terrain, aircraft and the cockpit the same way DCS's own objects are.
- Where the smoke is dense, its depth is passed on, so smoke and fire DCS draws later layer correctly with it
  (`write_depth`, `write_depth_opacity`).

## 3. When the renderer draws

- After DCS's volumetric clouds and before DCS's transparent effects (contrails, missile smoke), bloom and tone
  mapping, so the bursts are lit and bloomed like DCS's own effects and the 2D overlay (HUD symbology, text) stays on
  top (`draw_stage` `hdr_after_clouds`).
- Cloud occlusion (`cloud_occlusion`): each burst is dimmed by the amount of DCS cloud between the camera and the
  burst. A burst behind a cloud fades, a burst in front of one stays clear. `status.txt` shows the value per burst.
